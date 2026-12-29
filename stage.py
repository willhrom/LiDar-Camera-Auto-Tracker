"""Ties the lidar, the tracking and the camera together."""
import collections
import json
import math
import os
import sys
import threading
import time

import numpy as np

import aim
import camera
import lidar
import net
import outline
import practice
import share
import tracker

PRACTICE = "practice"
TAP = 0.18                   # seconds: how long the camera moves at the shortest tap
START = [[-4.0, 0.6], [4.0, 0.6], [4.0, 5.0], [-4.0, 5.0]]


class UserError(Exception):
    """A problem worth showing to the user as it is."""


def folder():
    if sys.platform == "darwin":
        return os.path.expanduser("~/Library/Application Support/Stage Follow")
    if sys.platform == "win32":
        return os.path.join(os.environ.get("APPDATA") or os.path.expanduser("~"), "Stage Follow")
    return os.path.join(os.environ.get("XDG_CONFIG_HOME") or os.path.expanduser("~/.config"), "stage-follow")


class Stage:
    def __init__(self, remember=True):
        self.lock = threading.RLock()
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
        self.camera, self.host, self.login = None, "", ["", ""]
        self.at, self.at_when = None, 0.0    # where the camera points, and when it said so
        self.speeds, self.measuring = camera.Speeds(), None
        self.spots, self.aim = [], None
        self.operator, self.following = aim.Operator(), False
        self.nudge, self.nudge_until = (0, 0), 0.0
        self.pull, self.pull_until = 0, 0.0  # zooming by hand
        self.told_turn = self.told_zoom = 0.0    # when the camera was last told to start
        self.tap = self.tap_zoom = None      # when a press came that the camera wasn't told about yet
        self.wake = threading.Event()        # somebody pressed a button: look at once
        self.trail = collections.deque(maxlen=12)
        self.closing = threading.Event()
        self.camera_note = ""
        self.networks = {"camera": "", "lidar": "", "phone": ""}      # which to use for what. "" is up to the system
        self.sender = None                   # offers this computer's lidar to another one
        self.source, self.sharing = "", False    # what was used last time
        self._load()
        self.control = threading.Thread(target=self._control, daemon=True)
        self.control.start()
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
            self.spots = [tuple(p) for p in s["spots"]]
            self.host, self.login = s["host"], s["login"]
            self.source, self.sharing = s.get("source", ""), s.get("sharing", False)
            self.networks.update({k: str(v) for k, v in s.get("networks", {}).items() if k in self.networks})
            self.speeds = camera.Speeds(**s["speeds"])
            if s["feel"] != [0.35, 0.6, 0.18]:       # how 1.1 was set. Nobody chose that
                self.operator.slack, self.operator.ease, self.operator.lead = s["feel"]
            if s.get("aim"):
                self.aim = aim.Aim(*s["aim"])
        except (OSError, ValueError, KeyError, TypeError):
            pass

    def save(self):
        if not self.remember or self.host == PRACTICE or self.pretend:
            return                           # practice doesn't touch the real setup
        with self.lock:
            t = self.tracker
            o = self.operator
            s = {"zone": t.zone, "ignore": t.ignore, "spots": self.spots, "host": self.host,
                 "login": self.login, "speeds": self.speeds.save(), "feel": [o.slack, o.ease, o.lead],
                 "aim": self.aim and self.aim.save(), "source": self.source, "sharing": self.sharing,
                 "shaped": self.shaped, "networks": self.networks,
                 "empty": t.background and [None if math.isinf(v) else round(v, 3)
                                            for v in t.background.far.tolist()]}
        try:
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
        t, o = self.tracker, self.operator
        t.zone, t.ignore, t.background = [list(c) for c in START], [], None
        self.spots, self.aim, self.shaped = [], None, "box"
        if not to_practice:
            feel, sharing = (o.slack, o.ease, o.lead), self.sharing
            if self.host == PRACTICE:
                self.camera, self.host, self.at = None, "", None
            self._load()
            (o.slack, o.ease, o.lead), self.sharing = feel, sharing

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

    def _turned(self, start, end, points):
        when = (start + end) / 2
        sender = self.sender
        if sender:                           # the other computer does the rest
            sender.publish(end - start, points)
        with self.lock:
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

    def network(self, use, name=""):
        """Keep the camera or the other computer to one of this computer's networks."""
        if use not in self.networks:
            raise UserError("There is no such connection.")
        if self.following:
            raise UserError("Press Hold first.")
        if name and name not in [n.id for n in net.networks()]:
            raise UserError("That network isn't connected any more.")
        self.networks[use] = str(name)
        self.save()
        self.say("")
        if use == "lidar":
            for end in (self.sender, self.lidar):
                if isinstance(end, (share.Sender, share.RemoteLidar)):
                    end.use(name)
        elif use == "camera" and self.camera and self.host != PRACTICE:
            self.camera.network = name
            try:
                self.camera.read()
                self.camera_note = ""
            except camera.CameraError as e:
                raise UserError(str(e)) from None

    def connect_camera(self, host, user="", password=""):
        self.hold()
        try:
            new = camera.PracticeCamera() if host == PRACTICE else camera.Camera(
                host, user, password, self.networks["camera"])
            at = new.read()
        except camera.CameraError as e:
            raise UserError(str(e)) from None
        with self.lock:
            if host != self.host and self.host and host != PRACTICE:
                self.speeds = camera.Speeds()
            self.camera, self.host, self.login = new, host if host == PRACTICE else new.host, [user, password]
            self.at, self.at_when, self.camera_note = at, time.monotonic(), ""
        if host == PRACTICE:
            self.speeds, self.spots, self.aim = camera.Speeds(), [], None
        self.save()

    def measure(self):
        """Sense all of the camera's speeds at once, by swinging it. It isn't needed: they are also
        sensed whenever it moves."""
        if not self.camera:
            raise UserError("Connect the camera first.")
        if self.measuring is not None:
            return
        self.hold()
        self.measuring = 0.0

        def work():
            def report(part):
                self.measuring = part
            try:
                made = camera.Speeds.measure(self.camera, report, self.closing.is_set)
                with self.lock:
                    self.speeds = made
                self.say("Camera speeds sensed.")
                self.save()
            except camera.CameraError as e:
                self.say(str(e), True)
            finally:
                self.measuring = None
        threading.Thread(target=work, daemon=True).start()

    def move(self, pan, tilt):
        """Turn by hand for as long as this keeps being called."""
        if self.measuring is None:
            self.following = False
            now, way = time.monotonic(), (max(-49, min(49, int(pan))), max(-49, min(49, int(tilt))))
            with self.lock:
                if not any(way):                     # a tap still counts, see _pressed
                    self.nudge_until = min(self.nudge_until, max(now, self.told_turn + TAP))
                else:
                    if way != self.nudge or now > self.nudge_until:
                        self.tap = now
                    self.nudge, self.nudge_until = way, now + 0.6
            self.wake.set()

    def zoom(self, speed):
        """Zoom for as long as this keeps being called. It may go on while following."""
        if self.measuring is None:
            now, speed = time.monotonic(), max(-49, min(49, int(speed)))
            with self.lock:
                if not speed:
                    self.pull_until = min(self.pull_until, max(now, self.told_zoom + TAP))
                else:
                    if speed != self.pull or now > self.pull_until:
                        self.tap_zoom = now
                    self.pull, self.pull_until = speed, now + 0.6
            self.wake.set()

    def _still(self):
        """Where they have stood for the last second, and where the camera has pointed."""
        with self.lock:
            now = time.monotonic()
            seen = np.array([p[1:] for p in self.trail if now - p[0] < 1.2]).reshape(-1, 2)
        if len(seen) < 6:
            raise UserError("Nobody is being followed. Have someone stand on the spot, and click "
                            "them on the stage if they aren't picked.")
        if np.ptp(seen, axis=0).max() > 0.35:
            raise UserError("Not saved: they kept moving. Stand still for a second.")
        if self.host == PRACTICE:            # there's no picture to go by, so it frames itself
            self.camera.frame(np.median(seen, axis=0))
            self.speeds.places = []
        try:
            a = self.camera.read()
            time.sleep(0.15)
            at = self.camera.read()
        except camera.CameraError as e:
            raise UserError(str(e)) from None
        if max(abs(a[0] - at[0]), abs(a[1] - at[1])) > 0.05:
            raise UserError("Not saved: the camera was still moving. Try again.")
        return seen, at

    def mark(self):
        """Save where the followed person stands together with where the camera points.

        Waits a few seconds for both of them to be still."""
        if not self.camera:
            raise UserError("Connect the camera first.")
        end = time.monotonic() + 5
        while True:
            try:
                seen, at = self._still()
                break
            except UserError:
                if time.monotonic() > end or self.closing.wait(0.1):
                    raise
        x, y = np.median(seen, axis=0)
        with self.lock:
            self.spots.append((float(x), float(y), *map(float, at)))
        self._solve()
        self.save()

    def unmark(self, number=None):
        with self.lock:
            self.spots = [] if number is None else [s for k, s in enumerate(self.spots) if k != number]
        self.hold()
        self._solve()
        self.save()

    def _solve(self):
        with self.lock:
            spots = list(self.spots)
        self.aim = None
        if len(spots) < 3:
            left = 3 - len(spots)
            self.say(f"Spot saved. {left} more to go." if spots else "")
            return
        try:
            self.aim = aim.solve(spots)
        except ValueError as e:
            self.say(str(e), True)
            return
        if self.aim.error > 1.5:
            self.say(f"The spots don't agree: one is {self.aim.error:.1f}° off. Remove the one that "
                     "looks wrong and save it again.", True)
        else:
            self.say("Lined up. The shot will be within "
                     f"{max(self.aim.error, 0.1):.1f}° of the saved spots.")

    # ---- following ----

    def start(self):
        if not self.lidar or self.lidar.status != "scanning":
            raise UserError("Connect the lidar first.")
        if self.tracker.background is None:
            raise UserError("Learn the empty stage first.")
        if self.walked is not None:
            raise UserError("Finish walking the edge first.")
        if not self.camera:
            raise UserError("Connect the camera first.")
        if not self.aim:
            raise UserError("Line up the camera first: save at least three spots.")
        if self.measuring is not None:
            raise UserError("Wait until the camera's speeds are sensed.")
        self.operator.reset(None)
        self.following = True
        self.say("")

    def hold(self):
        self.following = False

    @staticmethod
    def _pressed(now, until, tap):
        """Whether a button is down, or was and the camera hasn't heard of it yet.

        So even the quickest tap counts, however slow the camera or this computer is."""
        return now < until or tap is not None and now - tap < 2

    def _control(self):
        """Runs all the time. The only place that drives the camera while following."""
        sent, sent_when, steer, last, following = (0, 0), 0.0, None, time.monotonic(), False
        failed, kept = 0, time.monotonic()
        while not self.closing.is_set():
            box = self.camera
            if box is None or self.measuring is not None:
                time.sleep(0.05)
                sent = (0, 0)
                continue
            try:
                before = time.monotonic()
                at = box.read()
                now = time.monotonic()
                with self.lock:
                    if box is not self.camera:
                        continue
                    self.at, self.at_when = at, now
                    self.speeds.saw(now, at)
                    if self.following and not following:
                        steer, last = aim.Steer(self.speeds), now
                    following = self.following
                    want = (0, 0)
                    tap, tap_zoom = self.tap, self.tap_zoom
                    pull = self.pull if self._pressed(now, self.pull_until, tap_zoom) else 0
                    if self._pressed(now, self.nudge_until, tap):
                        want = self.nudge
                    elif following and self.aim and steer:
                        t, last = min(now - last, 0.25), now
                        want = self._steps(steer, at, now, t)
                if want != sent or (any(want) and now - sent_when > 0.5) or now - sent_when > 5 and following:
                    if want != sent:
                        self.speeds.told(time.monotonic(), want)
                    box.drive(*want)
                    sent, sent_when = want, time.monotonic()
                if pull != box.zooming:
                    box.pull(pull)
                self._heard(tap, tap_zoom)
                if any(want) and now - kept > 30:    # what was sensed is worth keeping
                    kept = now
                    threading.Thread(target=self.save, daemon=True).start()
                if failed:
                    failed, self.camera_note = 0, ""
                if following or any(want) or pull:
                    time.sleep(max(0.0, 0.055 - (time.monotonic() - before)))
                else:
                    self.wake.wait(0.12)
                    self.wake.clear()
            except camera.CameraError as e:
                failed += 1
                sent = None                          # say it again as soon as it answers
                if failed > 2:
                    self.camera_note = str(e)
                time.sleep(0.2)
            except Exception as e:  # never leave the camera turning
                self.following = False
                self.say(f"Something went wrong, so the camera was stopped. ({e})", True)
                box.stop()
                sent = (0, 0)
        if self.camera:
            self.camera.stop()

    def _heard(self, tap, tap_zoom):
        """The camera was told about these presses. Let each last a moment."""
        with self.lock:
            now = time.monotonic()
            if tap is not None:
                self.told_turn, self.nudge_until = now, max(self.nudge_until, now + TAP)
                if self.tap == tap:
                    self.tap = None
            if tap_zoom is not None:
                self.told_zoom, self.pull_until = now, max(self.pull_until, now + TAP)
                if self.tap_zoom == tap_zoom:
                    self.tap_zoom = None

    def _steps(self, steer, at, now, t):
        p, o = self.tracker.followed, self.operator
        if p:
            hidden = now - p.last > 0.5
            spot, speed = o.step(p.spot, p.speed * (0 if hidden else 1), 0 if hidden else now - p.when, t)
        elif o.spot is not None:                     # nobody: come to rest and hold the shot
            if o.moving:
                o.settle()
            spot, speed = o.step(o.anchor, np.zeros(2), 0, t)
        else:
            return (0, 0)
        return tuple(steer.steps(self.aim.angles(spot), self.aim.rates(spot, speed), at, t))

    # ---- for the window ----

    def feel(self, slack=None, ease=None, lead=None):
        o = self.operator
        if slack is not None:
            o.slack = max(0.0, min(2.0, float(slack)))
        if ease is not None:
            o.ease = max(0.2, min(2.5, float(ease)))
        if lead is not None:
            o.lead = max(0.0, min(0.5, float(lead)))
        self.save()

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
            now, t, o, s = time.monotonic(), self.tracker, self.operator, self.lidar
            xy = tracker.to_xy(self.turn) if len(self.turn) else np.empty((0, 2))
            lost = t.target is not None and t.lost_since is not None
            wait = None
            if self.learning is not None:
                wait = {"in": max(0, math.ceil(self.learn_from - now)), "part": len(self.learning) / 50}
            shot = None
            if self.aim:
                spot = o.spot if self.following and o.spot is not None else None
                shot = {"camera": [self.aim.x, self.aim.y], "spot": spot is not None and spot.tolist(),
                        "ray": self._ray()}
            return {
                "lidar": s and {"port": s.port, "status": s.status, "info": s.info, "message": s.message,
                                "remote": getattr(s, "name", None), "practice": self.pretend,
                                "via": net.through(getattr(s, "ours", ""))},
                "networks": [{"id": n.id, "label": n.label, "address": n.address} for n in net.networks()],
                "network": self.networks, "overlap": net.overlap(),
                "chosen": {use: net.label(id) for use, id in self.networks.items() if id},
                "source": self.source, "sharing": self.sender and {
                    "name": share.my_name(), "at": [n.address for n in net.networks()
                                                       if self.networks["lidar"] in ("", n.id)], "to": self.sender.receivers},
                "dots": np.round(xy, 2).tolist(), "found": np.round(self.dots, 2).tolist(),
                "people": [{"n": p.number, "x": round(float(p.x[0]), 2), "y": round(float(p.x[1]), 2),
                            "vx": round(float(p.x[2]), 2), "vy": round(float(p.x[3]), 2),
                            "hidden": now - p.last > 0.5, "target": p.number == t.target}
                           for p in t.people if p.sure],
                "lost": lost, "learned": t.background is not None, "learning": wait,
                "moved": self.moved > 0.25, "zone": t.zone, "ignore": t.ignore,
                "shape": self.shaped, "walk": None if self.walked is None else {
                    "path": np.round(self.walked, 2).tolist(), "closed": self.closed},
                "camera": {"host": self.host, "user": self.login[0], "on": self.camera is not None,
                           "via": net.through(self.camera.ours) if self.camera else "",
                           "at": self.at and [round(v, 2) for v in self.at], "trouble": self.camera_note,
                           "zoom": self.camera and self.camera.zoom is not None and round(self.camera.zoom, 2),
                           "sensed": self.speeds.sensed, "delay": round(self.speeds.delay, 2), "measuring": self.measuring},
                "spots": [[round(v, 2) for v in p] for p in self.spots], "shot": shot,
                "error": self.aim and round(self.aim.error, 2),
                "following": self.following, "feel": [o.slack, o.ease, o.lead],
                "note": self.note, "warn": self.warn}

    def _ray(self):
        """The direction the camera looks in, on the stage: a unit vector."""
        if not self.at:
            return None
        b = math.radians((self.at[0] - self.aim.turn) / self.aim.pan_way)
        return [round(math.sin(b), 4), round(math.cos(b), 4)]

    def close(self):
        self.following = False
        self.closing.set()
        self.control.join(4)
        self.disconnect()
