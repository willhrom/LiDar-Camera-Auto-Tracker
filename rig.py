"""One camera: how it's reached, where it stands, what its shot is like, and what it's doing."""
import collections
import math
import threading
import time

import numpy as np

import aim
import camera
import net

PRACTICE = "practice"
TAP = 0.18                   # seconds: how long the camera moves at the shortest tap


class UserError(Exception):
    """A problem worth showing to the user as it is."""


class Rig:
    """A camera on the speaker. All of them share the stage's lidar and whom it follows."""

    def __init__(self, stage, name):
        self.stage, self.lock, self.name = stage, stage.lock, name
        self.camera, self.host, self.login, self.network = None, "", ["", ""], ""
        self.at, self.at_when = None, 0.0    # where the camera points, and when it said so
        self.speeds, self.measuring = camera.Speeds(), None
        self.spots, self.aim = [], None
        self.operator, self.following = aim.Operator(), False
        self.nudge, self.nudge_until = (0, 0), 0.0
        self.trim = [0.0, 0.0]               # degrees that the shot was shifted by hand while following
        self.pull, self.pull_until = 0, 0.0  # zooming by hand
        self.told_turn = self.told_zoom = 0.0    # when the camera was last told to start
        self.tap = self.tap_zoom = None      # when a press came that the camera wasn't told about yet
        self.wake = threading.Event()        # somebody pressed a button: look at once
        self.closing = threading.Event()
        self.driven = collections.deque(maxlen=2000)     # what the camera did lately
        self.trouble = ""
        self.real = None                     # what to remember while a practice camera takes its place
        self.thread = threading.Thread(target=self._control, daemon=True)
        self.thread.start()

    # ---- what's remembered ----

    def saved(self):
        if self.host == PRACTICE:
            return self.real
        o = self.operator
        return {"name": self.name, "host": self.host, "login": self.login, "network": self.network,
                "speeds": self.speeds.save(), "spots": self.spots, "aim": self.aim and self.aim.save(),
                "feel": [o.slack, o.ease, o.lead], "style": o.style, "trim": self.trim}

    def load(self, s):
        o = self.operator
        self.name = str(s.get("name") or self.name)
        self.host, self.login, self.network = s["host"], s["login"], str(s.get("network", ""))
        self.spots = [tuple(p) for p in s["spots"]]
        self.speeds = camera.Speeds(**s["speeds"])
        if s["feel"] == [0.15, 0.25, 0]:                                 # Tight, until 2.0
            s["feel"] = [0.15, 0.22, 0.03]
        if s["feel"] not in ([0.35, 0.6, 0.18], [0.35, 0.35, 0.04], [0.25, 0.28, -0.03]):     # what it was once set to. Nobody chose that
            o.slack, o.ease, o.lead = s["feel"]
        style = s.get("style", "glide" if s.get("glide") else "")        # 2.2 only knew that one
        o.style = style if style in o.STYLES else ""
        if s.get("aim"):
            self.aim = aim.Aim(*s["aim"]).fit(self.spots)
        self.trim = [float(v) for v in s.get("trim", (0, 0))][:2]

    def say(self, text, warn=False):
        self.stage.say(f"{self.name}: {text}" if text and len(self.stage.rigs) > 1 else text, warn)

    # ---- the camera ----

    def connect(self, host, user="", password=""):
        self.hold()
        try:
            new = camera.PracticeCamera(self.stage.rigs.index(self)) if host == PRACTICE else camera.Camera(
                host, user, password, self.network)
            at = new.read()
        except camera.CameraError as e:
            raise UserError(str(e)) from None
        with self.lock:
            if host == PRACTICE != self.host:
                self.real = self.saved()
            elif self.host == PRACTICE and self.real and self.real["host"] == new.host:
                self.load(self.real)                 # back from practice: everything is as it was
            if host != self.host and self.host and host != PRACTICE:
                self.speeds = camera.Speeds()
            self.camera, self.host, self.login = new, host if host == PRACTICE else new.host, [user, password]
            self.at, self.at_when, self.trouble = at, time.monotonic(), ""
        if host == PRACTICE:
            self.speeds, self.spots, self.aim = camera.Speeds(), [], None
        self.stage.save()

    def use(self, network):
        """Keep the camera to one of this computer's networks."""
        self.network = network
        if self.camera and self.host != PRACTICE:
            self.camera.network = network
            try:
                self.camera.read()
                self.trouble = ""
            except camera.CameraError as e:
                raise UserError(str(e)) from None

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
                self.stage.save()
            except camera.CameraError as e:
                self.say(str(e), True)
            finally:
                self.measuring = None
        threading.Thread(target=work, daemon=True).start()

    def move(self, pan, tilt):
        """Turn by hand for as long as this keeps being called. While it follows, this shifts the
        framing, and it stays that way."""
        if self.measuring is None:
            now, way = time.monotonic(), (max(-49, min(49, int(pan))), max(-49, min(49, int(tilt))))
            with self.lock:
                if not any(way):                     # a tap still counts, see _pressed
                    self.nudge_until = min(self.nudge_until, max(now, self.told_turn + TAP))
                else:
                    if way != self.nudge or now > self.nudge_until:
                        self.tap = now
                    self.nudge, self.nudge_until = way, now + 0.6
            self.wake.set()

    def center(self):
        """Undo what was shifted by hand while following."""
        self.trim = [0.0, 0.0]
        self.stage.save()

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
            seen = np.array([p[1:] for p in self.stage.trail if now - p[0] < 1.2]).reshape(-1, 2)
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
            if not self.spots:
                self.trim = [0.0, 0.0]               # that was for another line-up
            self.spots.append((float(x), float(y), *map(float, at)))
        self._solve()
        self.stage.save()

    def unmark(self, number=None):
        with self.lock:
            self.spots = [] if number is None else [s for k, s in enumerate(self.spots) if k != number]
        self.hold()
        self._solve()
        self.stage.save()

    def _solve(self):
        with self.lock:
            spots = list(self.spots)
        self.aim = None
        if len(spots) < 3:
            left = 3 - len(spots)
            self.say(f"Spot saved. {left} more to go." if spots else "")
            return
        try:
            self.aim = aim.solve(spots).fit(spots)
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
        if not self.stage.lidar or self.stage.lidar.status != "scanning":
            raise UserError("Connect the lidar first.")
        if self.stage.tracker.background is None:
            raise UserError("Learn the empty stage first.")
        if self.stage.walked is not None:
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
            if box is None and self.host and self.host != PRACTICE:
                self._look()
                continue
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
                    self.driven.append((round(now, 3), *map(float, at), *(sent or (0, 0)), int(self.following)))
                    if self.following and not following:
                        steer, last = aim.Steer(self.speeds), now
                    following = self.following
                    want = (0, 0)
                    tap, tap_zoom = self.tap, self.tap_zoom
                    pull = self.pull if self._pressed(now, self.pull_until, tap_zoom) else 0
                    pressed = self._pressed(now, self.nudge_until, tap)
                    if pressed and not following:
                        want = self.nudge
                    elif following and self.aim and steer:
                        t, last = min(now - last, 0.5), now
                        if pressed:
                            self._shift(t)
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
                    threading.Thread(target=self.stage.save, daemon=True).start()
                if failed:
                    failed, self.trouble = 0, ""
                if following or any(want) or pull:
                    time.sleep(max(0.0, 0.055 - (time.monotonic() - before)))
                else:
                    self.wake.wait(0.12)
                    self.wake.clear()
            except camera.CameraError as e:
                failed += 1
                sent = None                          # say it again as soon as it answers
                if failed > 2:
                    self.trouble = str(e)
                time.sleep(0.2)
            except Exception as e:  # never leave the camera turning
                self.following = False
                self.say(f"Something went wrong, so the camera was stopped. ({e})", True)
                box.stop()
                sent = (0, 0)
        if self.camera:
            self.camera.stop()

    def _look(self):
        """The camera from last time: connect to it as soon as it's there. That doesn't move it."""
        host, login, network = self.host, self.login, self.network
        try:
            new = camera.Camera(host, *login, network)
            at = new.read()
        except camera.CameraError:
            self.closing.wait(3)
            return
        with self.lock:
            if self.camera is None and (host, login, network) == (self.host, self.login, self.network):
                self.camera, self.at, self.at_when = new, at, time.monotonic()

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

    def _shift(self, t):
        for k, step in enumerate(self.nudge):
            way = math.copysign(step / 22 * 0.9, self.speeds.speed(k, step)) if step else 0.0
            self.trim[k] = max(-10.0, min(10.0, self.trim[k] + way * min(t, 0.2)))

    @staticmethod
    def _late(steer):
        return steer.speeds.delay

    def _steps(self, steer, at, now, t):
        p, o = self.stage.tracker.followed, self.operator
        if p:
            hidden = now - p.last > 0.5
            spot, speed = o.step(p.spot, p.pace * (0 if hidden else 1), 0 if hidden else now - p.when, t, p.armed,
                                 self._late(steer), 0.0 if hidden else p.slowing)
        elif o.spot is not None:                     # nobody: come to rest and hold the shot
            if o.moving:
                o.settle()
            spot, speed = o.step(o.anchor, np.zeros(2), 0, t)
        else:
            return (0, 0)
        return tuple(steer.steps([a + b for a, b in zip(self.aim.angles(spot), self.trim)], self.aim.rates(spot, speed), at, t, o.RUSH, o.GAIN))

    # ---- for the window ----

    def feel(self, slack=None, ease=None, lead=None, style=None):
        o = self.operator
        if style is not None:
            o.style = style if style in o.STYLES else ""
        if slack is not None:
            o.slack = max(0.0, min(2.0, float(slack)))
        if ease is not None:
            o.ease = max(0.2, min(2.5, float(ease)))
        if lead is not None:
            o.lead = max(-0.3, min(0.5, float(lead)))
        self.stage.save()

    def state(self):
        o, shot = self.operator, None
        if self.aim:
            spot = o.spot if self.following and o.spot is not None else None
            shot = {"camera": [self.aim.x, self.aim.y], "spot": spot is not None and spot.tolist(), "ray": self._ray()}
        box = self.camera
        return {"name": self.name, "host": self.host, "user": self.login[0], "on": box is not None,
                "via": net.through(box.ours) if box else "", "network": self.network,
                "at": self.at and [round(v, 2) for v in self.at], "trouble": self.trouble,
                "zoom": box and box.zoom is not None and round(box.zoom, 2),
                "sensed": self.speeds.sensed, "delay": round(self.speeds.delay, 2), "measuring": self.measuring,
                "spots": [[round(v, 2) for v in p] for p in self.spots], "shot": shot,
                "trim": [round(v, 2) for v in self.trim], "error": self.aim and round(self.aim.error, 2), "following": self.following,
                "feel": [o.slack, o.ease, o.lead], "style": o.style}

    def _ray(self):
        """The direction the camera looks in, on the stage: a unit vector."""
        if not self.at:
            return None
        b = math.radians((self.at[0] - self.trim[0] - self.aim.turn) / self.aim.pan_way)
        return [round(math.sin(b), 4), round(math.cos(b), 4)]

    def close(self):
        self.following = False
        self.closing.set()
        self.wake.set()
        self.thread.join(4)
