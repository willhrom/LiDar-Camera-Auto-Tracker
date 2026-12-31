"""Ties the lidar, the tracking and the camera together."""
import base64
import collections
import gzip
import json
import math
import os
import re
import sys
import threading
import time

import numpy as np

import lidar
import net
import outline
import practice
import rig
import share
import tracker

from rig import PRACTICE, UserError
MOST = 4                     # cameras
START = [[-4.0, 0.6], [4.0, 0.6], [4.0, 5.0], [-4.0, 5.0]]


def folder():
    if sys.platform == "darwin":
        return os.path.expanduser("~/Library/Application Support/Stage Follow")
    if sys.platform == "win32":
        return os.path.join(os.environ.get("APPDATA") or os.path.expanduser("~"), "Stage Follow")
    return os.path.join(os.environ.get("XDG_CONFIG_HOME") or os.path.expanduser("~/.config"), "stage-follow")


class Stage:
    def __init__(self, remember=True):
        self.lock, self.writing = threading.RLock(), threading.Lock()
        self.remember = remember
        self.note, self.warn = "", False
        self.lidar = None
        self.tracker = tracker.Tracker()
        self.tracker.zone = [list(c) for c in START]
        self.shaped = "box"                  # "walk": its edge still has to be walked. "own": it was, or was drawn
        self.walked = None                   # places along the edge, while somebody walks it
        self.walker, self.closed = None, False
        self.learning = None                 # turns of the empty stage
        self.learn_from = 0.0
        self.turn, self.dots = [], np.empty((0, 2))
        self.moved = 0.0
        self.trail = collections.deque(maxlen=12)
        self.closing = threading.Event()
        self.kept = collections.deque(maxlen=900)        # the last 90 seconds from the lidar
        self.networks = {"lidar": "", "phone": ""}      # which to use for what. "" is up to the system
        self.sender = None                   # offers this computer's lidar to another one
        self.source, self.sharing = "", False    # what was used last time
        self.rigs = [rig.Rig(self, "Camera 1")]
        self._load()
        threading.Thread(target=self._mind, daemon=True).start()
        if self.sharing and self.source:         # the one at the stage starts by itself
            try:
                self.connect(self.source)
                self.share(True)
            except UserError as e:
                self.say(str(e), True)

    # ---- what's remembered ----

    def _file(self):
        return os.path.join(folder(), "stage.json")

    def _load(self):
        if not self.remember:
            return
        try:
            with open(self._file(), encoding="utf-8") as f:
                s = json.load(f)
            t = self.tracker
            t.zone, t.ignore = s["zone"], s["ignore"]
            self.shaped = s.get("shaped", "box")
            if s.get("empty"):
                t.background = tracker.Background([math.inf if v is None else v for v in s["empty"]])
            self.source, self.sharing = s.get("source", ""), s.get("sharing", False)
            self.networks.update({k: str(v) for k, v in s.get("networks", {}).items() if k in self.networks})
            habits = [max(0.01, float(v)) for v in s.get("habits", ())]
            if len(habits) == len(tracker.Brakes.WAYS):
                t = self.tracker
                t.brakes = tracker.Brakes(np.array(habits) / sum(habits))
            # Before 2.0 there was one camera, and what belongs to it stood right here.
            cameras = s.get("cameras") or [{**s, "name": "", "network": s.get("networks", {}).get("camera", "")}]
            for k, c in enumerate(cameras[:MOST]):
                if k == len(self.rigs):
                    self.rigs.append(rig.Rig(self, f"Camera {k + 1}"))
                self.rigs[k].load(c)
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def save(self):
        if not self.remember or self.pretend:
            return                           # practice doesn't touch the real setup
        with self.lock:
            t = self.tracker
            s = {"zone": t.zone, "ignore": t.ignore, "source": self.source, "sharing": self.sharing,
                 "shaped": self.shaped, "habits": np.round(t.brakes.habits, 3).tolist(), "networks": self.networks,
                 "cameras": [c for c in (r.saved() for r in self.rigs) if c],
                 "empty": t.background and [None if math.isinf(v) else round(v, 3)
                                            for v in t.background.far.tolist()]}
        try:
            with self.writing:                       # the cameras may want to save at the same moment
                os.makedirs(folder(), exist_ok=True)
                part = self._file() + ".part"
                with open(os.open(part, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w",
                          encoding="utf-8") as f:
                    json.dump(s, f)
                os.replace(part, self._file())
        except OSError as e:
            self.say(f"Couldn't save the setup. ({e})", True)

    def say(self, text, warn=False):
        self.note, self.warn = text, warn

    # ---- the lidar ----

    @property
    def pretend(self):
        """Whether the stage is a practice one, here or on the other computer."""
        s = self.lidar
        return isinstance(s, practice.PracticeLidar) or bool(getattr(s, "practice", False))

    def _open(self, port):
        try:
            source = practice.PracticeLidar() if port == PRACTICE \
                else share.RemoteLidar(port[4:], network=self.networks["lidar"]) if port.startswith("net:") else lidar.Lidar(port)
        except lidar.LidarError as e:
            raise UserError(str(e)) from None
        source.listener = self._turned
        return source

    def connect(self, port):
        source, before = self._open(str(port)), self.pretend
        self.disconnect()
        with self.lock:
            if before != (port == PRACTICE):         # practice and the real setup never mix
                self._change_stage(port == PRACTICE)
            self.lidar, self.source = source, str(port)
            self.tracker.people, self.tracker.target = [], None
        source.start()
        self.say("")
        if port != PRACTICE:
            self.save()

    def _change_stage(self, to_practice):
        t = self.tracker
        t.zone, t.ignore, t.background, self.shaped = [list(c) for c in START], [], None, "box"
        t.brakes, t.braking = tracker.Brakes(), None
        old, self.rigs = self.rigs, [rig.Rig(self, "Camera 1")]
        for r in old:                                # each waits for its thread, which may want our lock
            threading.Thread(target=r.close, daemon=True).start()
        if not to_practice:
            sharing = self.sharing
            self._load()
            self.sharing = sharing

    def disconnect(self):
        self._end_walk()
        self.hold()
        self._stop_sharing()
        with self.lock:
            old, self.lidar, self.learning = self.lidar, None, None
        if old:
            old.listener = None
            old.close()

    def _mind(self):
        """Bring a lidar back by itself after a loose cable or a power cut."""
        while not self.closing.wait(2):
            with self.lock:
                old = self.lidar
                if not isinstance(old, lidar.Lidar) or old.status != "error" \
                        or not (old.turns or getattr(old, "again", False) or self.sender):
                    continue
                new = self._open(old.port)
                new.again, new.message = True, old.message
                old.listener, self.lidar = None, new
            new.start()

    def share(self, on):
        """Start or stop sending this computer's lidar to another one."""
        if not on:
            self._stop_sharing()
            self.sharing = False
            self.save()
            return
        if not self.lidar or isinstance(self.lidar, share.RemoteLidar):
            raise UserError("Connect a lidar that's plugged into this computer first.")
        if self.sender:
            return
        self.hold()

        def news():
            s = self.lidar
            return {"status": s.status if s else "closed", "message": s.message if s else "",
                    "info": s.info if s else "", "practice": isinstance(s, practice.PracticeLidar)}

        def clear(empty):
            if isinstance(self.lidar, practice.PracticeLidar):
                self.lidar.empty = empty
        try:
            self.sender = share.Sender(news, clear, network=self.networks["lidar"])
        except OSError:
            raise UserError("Couldn't start sending. Is Stage Follow open twice?") from None
        self.sharing = True
        self.save()

    def _stop_sharing(self):
        old, self.sender = self.sender, None
        if old:
            old.close()

    def _empty(self, on):
        if isinstance(self.lidar, practice.PracticeLidar):
            self.lidar.empty = on
        elif isinstance(self.lidar, share.RemoteLidar) and self.lidar.practice:
            self.lidar.clear(on)

    def learn(self):
        """Remember the empty stage. Starts in a few seconds, so that people can step off."""
        if not self.lidar or self.lidar.status != "scanning":
            raise UserError("Connect the lidar first.")
        self._end_walk()
        self.hold()
        with self.lock:
            self.learning, self.learn_from = [], time.monotonic() + (1 if self.pretend else 5)
            self.tracker.background, self.tracker.people = None, []
        self._empty(True)
        self.say("")

    def _passed(self, start, end, points):
        """When the lidar's beam passed the one who is followed. It takes a tenth of a second to get around."""
        p = self.tracker.followed
        if p is None or len(points) < 2:
            return (start + end) / 2
        first, last = points[0][0], points[-1][0]
        way = (last - first) % 360 or 360.0
        way = way if way > 180 else 360.0            # it ends about where it began
        start = end - min(0.12, max(0.09, end - start))      # one turn, whenever the last one ended
        return start + (end - start) * min(1.0, (tracker.bearing(p.spot) - first) % 360 / way)

    def _turned(self, start, end, points):
        when = self._passed(start, end, points)
        sender = self.sender
        if sender:                           # the other computer does the rest
            sender.publish(end - start, points)
        with self.lock:
            self.kept.append((start, end, share.pack(points)))
            self.turn = points
            if self.learning is not None:
                if end > self.learn_from:
                    self.learning.append(points)
                if len(self.learning) >= 50:
                    self.tracker.background = tracker.Background.learn(self.learning)
                    self.learning, self.moved = None, 0.0
                    self._empty(False)
                    self.say("Empty stage learned. Now walk its edge." if self.shaped == "walk"
                             else "Empty stage learned. People show up as soon as they step on.")
                    threading.Thread(target=self.save, daemon=True).start()
                return
            self.dots = self.tracker.add(points, when)
            if self.tracker.background is not None and points:
                self.moved += 0.05 * (self.tracker.background.moved(tracker.to_xy(points)) - self.moved)
            p = self.tracker.followed
            if self.lidar:                       # end the next turn right after them
                self.lidar.cut = None if p is None else tracker.bearing(p.spot) + math.degrees(
                    math.atan2(0.4, max(0.5, math.hypot(*p.spot)))) + 2
            if p and p.when - p.last < 0.2:
                self.trail.append((when, *p.spot))
                if self.walked is not None and p.sure:
                    self._step(p)

    # ---- the outline ----

    def shape(self):
        """The stage isn't a rectangle, so its edge has to be walked."""
        self.hold()
        self.shaped = "walk"
        self.save()

    def walk(self, do):
        """Start following somebody along the edge, use that as the outline, or forget it."""
        if do == "start":
            if not self.lidar or self.lidar.status != "scanning":
                raise UserError("Connect the lidar first.")
            if self.learning is not None or self.tracker.background is None:
                raise UserError("Learn the empty stage first.")
            self.hold()
            with self.lock:
                t = self.tracker
                t.everywhere, t.people, t.target = True, [], None
                self.walked, self.walker, self.closed = [], None, False
            if isinstance(self.lidar, practice.PracticeLidar):
                self.lidar.walk = time.monotonic()
            self.say("")
        elif do == "use":
            with self.lock:
                corners = outline.shape(self.walked or [])
                if corners is None:
                    raise UserError("That isn't a way around the stage yet. Keep walking along the edge.")
                self.tracker.zone, self.shaped = corners, "own"
            self._end_walk()
            self.say("The outline is saved. Fix details with Edit areas.")
            self.save()
        else:
            self._end_walk()

    def _step(self, p):
        if p.number != self.walker:                  # somebody else was clicked, or they were lost
            near = self.walked and math.dist(self.walked[-1], p.spot) < 2.5
            self.walked, self.walker = self.walked if near else [], p.number
        if not self.walked or math.dist(self.walked[-1], p.spot) > 0.12:
            self.walked.append([float(v) for v in p.spot])
            del self.walked[:-2000]
            if len(self.walked) % 5 == 0:
                self.closed = outline.lap(outline.thin(self.walked, 0.25))[1]

    def _end_walk(self):
        with self.lock:
            if self.walked is not None:
                self.walked, self.tracker.everywhere = None, False
                self.tracker.people, self.tracker.target = [], None
            if isinstance(self.lidar, practice.PracticeLidar):
                self.lidar.walk = None

    # ---- the camera ----

    def network(self, use, name="", cam=0):
        """Keep the camera or the other computer to one of this computer's networks."""
        name = str(name)
        if name and name not in [n.id for n in net.networks()]:
            raise UserError("That network isn't connected any more.")
        if use == "camera":
            r = self._rig(cam)
            if r.following:
                raise UserError("Press Hold first.")
            try:
                r.use(name)
            finally:
                self.save()
            return
        if use not in self.networks:
            raise UserError("There is no such connection.")
        if self.following:
            raise UserError("Press Hold first.")
        self.networks[use] = name
        self.save()
        self.say("")
        if use == "lidar":
            for end in (self.sender, self.lidar):
                if isinstance(end, (share.Sender, share.RemoteLidar)):
                    end.use(name)

    # ---- the cameras ----

    def _rig(self, cam):
        try:
            return self.rigs[int(cam)]
        except (IndexError, ValueError):
            raise UserError("That camera was removed.") from None

    def add_camera(self):
        with self.lock:
            if len(self.rigs) >= MOST:
                raise UserError(f"{MOST} cameras are the most.")
            taken = {r.name for r in self.rigs}
            self.rigs.append(rig.Rig(self, next(n for n in (f"Camera {k}" for k in range(1, 9)) if n not in taken)))
        self.save()

    def remove_camera(self, cam):
        r = self._rig(cam)
        if r.following:
            raise UserError("Press Hold first.")
        with self.lock:
            self.rigs.remove(r)
            if not self.rigs:
                self.rigs.append(rig.Rig(self, "Camera 1"))
        r.close()
        self.save()

    def name_camera(self, cam, name):
        self._rig(cam).name = re.sub(r"\s+", " ", str(name)).strip()[:24] or f"Camera {int(cam) + 1}"
        self.save()

    def connect_camera(self, host, user="", password="", cam=0):
        r = self._rig(cam)
        clean = str(host).strip().removeprefix("http://").strip("/")
        if host != PRACTICE and any(o is not r and o.camera and o.host == clean for o in self.rigs):
            raise UserError("Another camera here already uses that address.")
        r.connect(host, user, password)

    def measure(self, cam=0):
        self._rig(cam).measure()

    def move(self, pan, tilt, cam=0):
        self._rig(cam).move(pan, tilt)

    def zoom(self, speed, cam=0):
        self._rig(cam).zoom(speed)

    def mark(self, cam=0):
        self._rig(cam).mark()

    def unmark(self, number=None, cam=0):
        self._rig(cam).unmark(number)

    def center(self, cam=0):
        self._rig(cam).center()

    def feel(self, slack=None, ease=None, lead=None, style=None, cam=0):
        self._rig(cam).feel(slack, ease, lead, style)

    @property
    def following(self):
        return any(r.following for r in self.rigs)

    def start(self, cam=None):
        """Follow with one camera, or with all that are ready."""
        if cam is not None:
            return self._rig(cam).start()
        trouble, ready = None, 0
        for r in list(self.rigs):
            try:
                r.start()
                ready += 1
            except UserError as e:
                trouble = trouble or e
        if not ready:
            raise trouble

    def hold(self, cam=None):
        for r in list(self.rigs) if cam is None else [self._rig(cam)]:
            r.hold()

    def record(self):
        """Save the last 90 seconds as a file, to find out later what went wrong."""
        with self.lock:
            if not self.kept:
                raise UserError("Connect the lidar first.")
            t, now = self.tracker, time.monotonic()
            data = {"format": 2, "zone": t.zone, "ignore": t.ignore, "now": now,
                    "empty": t.background and [None if math.isinf(v) else round(v, 3) for v in t.background.far.tolist()],
                    "cameras": [{"aim": r.aim and r.aim.save(), "speeds": r.speeds.save(),
                                 "feel": [r.operator.slack, r.operator.ease, r.operator.lead], "style": r.operator.style,
                                 "driven": [list(d) for d in r.driven]} for r in self.rigs],
                    "turns": [[round(a, 3), round(b, 3), base64.b64encode(p).decode()] for a, b, p in self.kept]}
        place = os.path.join(os.path.expanduser("~"), "Downloads")
        name = time.strftime("Stage Follow recording %Y-%m-%d %H.%M.%S.json.gz")
        try:
            if not os.path.isdir(place):
                place = os.path.expanduser("~")
            with gzip.open(os.path.join(place, name), "wt", encoding="utf-8") as f:
                json.dump(data, f)
        except OSError as e:
            raise UserError(f"Couldn't save the recording. ({e})") from None
        self.say(f"Saved in {os.path.basename(place)}: {name}")

    # ---- following ----

    # ---- for the window ----

    def areas(self, zone, ignore):
        def clean(c):
            c = [[float(x), float(y)] for x, y in c]
            if len(c) < 3 or len(c) > 40 or not np.isfinite(c).all():
                raise UserError("That area needs at least three corners.")
            return c
        with self.lock:
            self.tracker.zone, self.tracker.ignore = clean(zone), [clean(a) for a in ignore[:20]]
            xs, ys = ({round(p[k], 3) for p in self.tracker.zone} for k in (0, 1))
            self.shaped = "box" if len(self.tracker.zone) == 4 and len(xs) == len(ys) == 2 else "own"
        self.save()

    def follow_person(self, number):
        with self.lock:
            self.tracker.follow(int(number))

    def state(self):
        with self.lock:
            now, t, s = time.monotonic(), self.tracker, self.lidar
            xy = tracker.to_xy(self.turn) if len(self.turn) else np.empty((0, 2))
            p = t.followed
            veiled = p is not None and p.when - p.last > 0.3 and p.when - p.veiled < 0.5
            lost = t.target is not None and t.lost_since is not None and not veiled
            wait = None
            if self.learning is not None:
                wait = {"in": max(0, math.ceil(self.learn_from - now)), "part": len(self.learning) / 50}
            return {
                "lidar": s and {"port": s.port, "status": s.status, "info": s.info, "message": s.message,
                                "remote": getattr(s, "name", None), "practice": self.pretend,
                                "via": net.through(getattr(s, "ours", ""))},
                "networks": [{"id": n.id, "label": n.label, "address": n.address} for n in net.networks()],
                "network": self.networks, "overlap": net.overlap(),
                "chosen": {id: net.label(id) for id in (*self.networks.values(), *(r.network for r in self.rigs)) if id},
                "source": self.source, "sharing": self.sender and {
                    "name": share.my_name(), "at": [n.address for n in net.networks()
                                                       if self.networks["lidar"] in ("", n.id)], "to": self.sender.receivers},
                "dots": np.round(xy, 2).tolist(), "found": np.round(self.dots, 2).tolist(),
                "people": [{"n": p.number, "x": round(float(p.x[0]), 2), "y": round(float(p.x[1]), 2),
                            "vx": round(float(p.x[2]), 2), "vy": round(float(p.x[3]), 2),
                            "hidden": now - p.last > 0.5, "target": p.number == t.target}
                           for p in t.people if p.sure],
                "lost": lost, "veiled": veiled, "learned": t.background is not None, "learning": wait,
                "moved": self.moved > 0.25, "zone": t.zone, "ignore": t.ignore,
                "shape": self.shaped, "walk": None if self.walked is None else {
                    "path": np.round(self.walked, 2).tolist(), "closed": self.closed},
                "cameras": [r.state() for r in self.rigs], "most": MOST, "following": self.following,
                "note": self.note, "warn": self.warn}

    def close(self):
        if self.tracker.brakes.stops:                # how they stop is worth remembering
            self.save()
        self.closing.set()
        closers = [threading.Thread(target=r.close) for r in self.rigs]      # all cameras stop at once
        for t in closers:
            t.start()
        for t in closers:
            t.join(6)
        self.disconnect()
