"""Drives a Panasonic AW-UE150A over the network, or a made-up one for practice.

Pan and tilt are in degrees. Speeds are the camera's own steps, -49 to 49.
"""
import http.client
import math
import re
import threading
import time
import urllib.error
import urllib.parse
import urllib.request

import numpy as np

import net

UNITS = 0x52F5 / 175         # position units per degree
GAP = 0.045                  # the camera wants 40 ms between commands


class CameraError(Exception):
    """A problem worth showing to the user as it is."""


class Refused(CameraError):
    """The camera doesn't know a command, or doesn't take it now."""


class _Through(urllib.request.HTTPHandler):
    """Opens connections on the camera's network, and notes which one that was."""

    def __init__(self, box):
        super().__init__()
        self.box = box

    def http_open(self, request):
        def make(host, **more):
            link = http.client.HTTPConnection(host, **more)
            link._create_connection = self.connect
            return link
        return self.do_open(make, request)

    def connect(self, address, timeout, *_):
        s = net.connect(*address, timeout, self.box.network)
        self.box.ours = s.getsockname()[0]
        return s


class Camera:
    short = False            # whether it only knows the simpler question for where it points
    network = ours = ""      # the network to use, if one was chosen, and our address there

    def __init__(self, host, user="", password="", network=""):
        self.network = network
        self.host = host.strip().removeprefix("http://").strip("/")
        if not re.fullmatch(r"[\w.\-]+(:\d+)?", self.host):
            raise CameraError("That isn't a network address. It looks like 192.168.0.10.")
        handlers = [urllib.request.ProxyHandler({}), _Through(self)]      # straight to the camera
        if user:
            book = urllib.request.HTTPPasswordMgrWithDefaultRealm()
            book.add_password(None, f"http://{self.host}/", user, password)
            handlers += [urllib.request.HTTPDigestAuthHandler(book),
                         urllib.request.HTTPBasicAuthHandler(book)]
        self.opener = urllib.request.build_opener(*handlers)
        self.lock, self.last = threading.Lock(), 0.0
        self.zoom, self.zooming = None, 0      # 0 is wide, 1 is tight; and how fast it changes

    def _ask(self, command, timeout=1.0):
        url = f"http://{self.host}/cgi-bin/aw_ptz?cmd={urllib.parse.quote(command)}&res=1"
        with self.lock:
            time.sleep(max(0.0, self.last + GAP - time.monotonic()))
            try:
                with self.opener.open(url, timeout=timeout) as reply:
                    text = reply.read(200).decode("ascii", "replace").strip()
            except urllib.error.HTTPError as e:
                if e.code == 401:
                    raise CameraError("The camera wants a user name and password.") from None
                raise CameraError(f"The camera answered with error {e.code}.") from None
            except (OSError, http.client.HTTPException, ValueError) as e:
                if isinstance(getattr(e, "reason", None), net.Gone):
                    raise CameraError(str(e.reason)) from None
                raise CameraError(f"No answer from {self.host}. " + (
                    net.advice(self.host, self.network) or "Check the address and that this "
                    "computer is on the camera's network.")) from None
            finally:
                self.last = time.monotonic()
        if text.lower().startswith("er2"):
            raise CameraError("The camera is in standby. Turn it on first.")
        if text.lower().startswith("er"):
            raise Refused(f"The camera didn't accept a command ({text}).")
        return text

    def read(self):
        """Where it points: (pan, tilt)."""
        if self.short:
            return self._read_short()
        try:
            text = self._ask("#PTV")
        except Refused:                              # not every model knows this one
            self.short = True
            return self._read_short()
        m = re.match(r"pTV([0-9A-F]{4})([0-9A-F]{4})([0-9A-F]{3})?", text, re.I)
        if not m:
            raise CameraError(f"The camera's answer makes no sense ({text[:30]}).")
        if m[3]:
            self.zoom = (int(m[3], 16) - 0x555) / (0xFFF - 0x555)
        return (int(m[1], 16) - 0x8000) / UNITS, (0x8000 - int(m[2], 16)) / UNITS

    def _read_short(self):
        text = self._ask("#APC")
        m = re.match(r"aPC([0-9A-F]{4})([0-9A-F]{4})", text, re.I)
        if not m:
            raise CameraError(f"The camera's answer makes no sense ({text[:30]}).")
        return (int(m[1], 16) - 0x8000) / UNITS, (0x8000 - int(m[2], 16)) / UNITS

    def drive(self, pan, tilt):
        pan, tilt = (max(-49, min(49, int(v))) for v in (pan, tilt))
        self._ask(f"#PTS{50 + pan:02d}{50 + tilt:02d}")

    def pull(self, speed):
        """Zoom in, or out if it's below 0: -49 to 49. It goes on until it's told 0."""
        speed = max(-49, min(49, int(speed)))
        self.zooming = speed or self.zooming         # until the stop has arrived
        self._ask(f"#Z{50 + speed:02d}")
        self.zooming = speed

    def stop(self):
        """Stop, and try hard: a lost stop would leave it turning."""
        for turn in range(4):
            try:
                self.drive(0, 0)
                if self.zooming:
                    self.pull(0)
                return True
            except CameraError:
                time.sleep(0.1)
        return False


# Where practice cameras stand: x, y and height over chests.
PLACES = ((1.5, -14.0, 2.6), (-8.0, -10.0, 2.2), (9.0, -9.0, 2.4), (0.0, -20.0, 3.4))


class PracticeCamera(Camera):
    """Moves like a real one, with some lag, but only on paper."""

    QUICK = 0.75             # not quite typical, so that there is something to sense

    def __init__(self, number=0):
        self.place = PLACES[number % len(PLACES)]
        self.host, self.zoom, self.lock = "practice", 0.4, threading.Lock()
        self.zooming = 0
        self.at, self.rate, self.want = [0.0, 4.0], [0.0, 0.0], [0.0, 0.0]
        self.when = time.monotonic()

    def frame(self, spot):
        """Point straight at someone on the practice stage."""
        x, y, h = self.place
        dx, dy = spot[0] - x, spot[1] - y
        with self.lock:
            self._run()
            self.at = [math.degrees(math.atan2(dx, dy)) + 7,
                       1.5 - math.degrees(math.atan2(h, math.hypot(dx, dy)))]
            self.rate, self.want = [0.0, 0.0], [0.0, 0.0]

    @staticmethod
    def speed(step):
        return math.copysign(0.08 * (60 / 0.08) ** ((abs(step) - 1) / 48), step) if step else 0.0

    def _run(self):
        now = time.monotonic()
        while self.when < now:
            t = min(0.005, now - self.when)
            for k in (0, 1):
                self.rate[k] += (self.want[k] - self.rate[k]) * t / 0.08
                self.at[k] += self.rate[k] * t
            self.zoom = max(0.0, min(1.0, self.zoom + self.zooming / 49 * 0.4 * t))
            self.when += t

    def read(self):
        with self.lock:
            time.sleep(0.012)
            self._run()
            return (round(self.at[0] * UNITS) / UNITS, round(self.at[1] * UNITS) / UNITS)

    def drive(self, pan, tilt):
        with self.lock:
            time.sleep(0.012)
            self._run()
            self.want = [self.QUICK * self.speed(max(-49, min(49, int(v)))) for v in (pan, tilt)]

    def pull(self, speed):
        with self.lock:
            time.sleep(0.012)
            self._run()
            self.zooming = max(-49, min(49, int(speed)))


STEPS = (1, 3, 6, 10, 14, 18, 22, 26, 30, 34, 38, 42)


class Speeds:
    """Which step gives which speed, for pan and for tilt, and how late the camera answers.

    It starts from what is typical, and corrects itself from how the camera really moves: every
    command is compared with the way covered. So it also keeps up when the zoom changes the speeds.
    """
    DELAYS = tuple(round(0.03 * k, 2) for k in range(1, 13))    # seconds that are tried out
    TYPICAL = 0.12
    WINDOW = 0.45            # seconds of movement compared at a time
    LEARN = 2.0              # how much of a difference is believed, per second of movement

    def __init__(self, steps=None, pan=None, tilt=None, measured=False, delay=None):
        self.steps = list(steps or [1, 49])
        table = [list(pan or [0.08, 60.0]), list(tilt or [0.08, 60.0])]
        self.sign = [1 if t[-1] > 0 else -1 for t in table]
        table = [[max(abs(v), 1e-3) for v in t] for t in table]
        for t in table:                              # faster steps are never slower
            for i in range(1, len(t)):
                t[i] = max(t[i], t[i - 1] * 1.001)
        if len(self.steps) < 6:                      # enough places to bend the curve at
            new = (*STEPS, 49)
            table = [np.exp(np.interp(new, self.steps, np.log(t))).tolist() for t in table]
            self.steps = list(new)
        self.table = table
        self.measured = measured
        self.delay = delay or self.TYPICAL
        self.moved = [0.0, 0.0]                      # degrees it has learned from
        self._forget()

    def _forget(self):
        self.orders, self.places = [(-1e9, (0, 0))], []
        self.misses = np.zeros(len(self.DELAYS))
        self.agree, self.sized = [0.0, 0.0], [0.0, 0.0]

    @property
    def sensed(self):
        """Whether enough was seen to trust it."""
        return self.measured or self.moved[0] > 15

    def _parts(self, step):
        """Between which two places of the table a step lies: (index, share of the upper one)."""
        i = 0
        while i < len(self.steps) - 2 and abs(step) > self.steps[i + 1]:
            i += 1
        return i, (abs(step) - self.steps[i]) / (self.steps[i + 1] - self.steps[i])

    def speed(self, axis, step):
        """Degrees a second at a step."""
        if not step:
            return 0.0
        i, k = self._parts(step)
        t = self.table[axis]
        size = math.exp(math.log(t[i]) * (1 - k) + math.log(t[i + 1]) * k)
        return math.copysign(size, step * self.sign[axis])

    def step(self, axis, rate):
        """The step for a speed in degrees a second."""
        table, size = self.table[axis], abs(rate)
        if size < table[0] / 2:
            return 0
        logs = [math.log(v) for v in table]
        x = math.log(size)
        i = 0
        while i < len(logs) - 2 and x > logs[i + 1]:
            i += 1
        s = self.steps[i] + (x - logs[i]) / (logs[i + 1] - logs[i]) * (self.steps[i + 1] - self.steps[i])
        return int(math.copysign(max(1, min(49, round(s))), rate * self.sign[axis]))

    # ---- sensing ----

    def told(self, when, steps):
        """The camera was given these steps."""
        self.orders.append((when, tuple(steps)))
        while len(self.orders) > 2 and self.orders[1][0] < when - 1.5:
            self.orders.pop(0)

    def _spans(self, start, end):
        """What it was told between two moments: [(seconds, steps)]."""
        out = []
        for k, (when, steps) in enumerate(self.orders):
            till = self.orders[k + 1][0] if k + 1 < len(self.orders) else 1e18
            t = min(till, end) - max(when, start)
            if t > 0:
                out.append((t, steps))
        return out

    def saw(self, when, at):
        """The camera said where it points. Learn from it."""
        if self.places and not 0 < when - self.places[-1][0] < 0.35:
            self.places = []                         # a gap: nothing to compare with
        self.places.append((when, tuple(at)))
        if len(self.places) < 3:
            return
        start, there = self.places[-3]
        # Which delay explains the last bit of movement best?
        told = [self._spans(start - d, when - d) for d in self.DELAYS]
        if any(len(set(steps for _, steps in spans)) > 1 for spans in told):
            miss = np.zeros(len(self.DELAYS))
            for axis in (0, 1):
                way = at[axis] - there[axis]
                miss += [(way - sum(t * self.speed(axis, s[axis]) for t, s in spans)) ** 2 for spans in told]
            if miss.max() > 1e-4:
                self.misses = self.misses * 0.99 + miss / miss.max()
                if self.misses.max() > 8:
                    best = self.DELAYS[int(self.misses.argmin())]
                    self.delay += 0.03 * (best - self.delay)
        while len(self.places) > 3 and self.places[1][0] < when - self.WINDOW:
            self.places.pop(0)
        start, there = self.places[0]
        if when - start < self.WINDOW * 0.8:
            return
        spans = self._spans(start - self.delay, when - self.delay)
        # The stretches overlap, more so on a fast computer. So only what is new counts.
        new = when - self.places[-2][0]
        for axis in (0, 1):
            self._learn(axis, at[axis] - there[axis], spans, new, new / (when - start))

    def _learn(self, axis, way, spans, seconds, part_new):
        share, due, total = [0.0] * len(self.steps), 0.0, 0.0
        for t, steps in spans:
            if steps[axis]:
                v = t * self.speed(axis, steps[axis])
                i, k = self._parts(steps[axis])
                share[i] += v * (1 - k)
                share[i + 1] += v * k
                due += v
                total += abs(v)
        if total < 0.06 or abs(due) < 0.6 * total:   # hardly moving, or it was turning around
            return
        if self.moved[axis] < 15 and not self.measured:
            # Does it turn the other way? Some do when they hang upside down.
            self.agree[axis] = self.agree[axis] * 0.95 + way * due
            self.sized[axis] = self.sized[axis] * 0.95 + due * due
            if self.agree[axis] < -0.15 * self.sized[axis] and self.sized[axis] > 0.05:
                self.sign[axis] *= -1
                self.agree[axis] = self.sized[axis] = 0.0
                return
        if not 0.12 < way / due < 8:                 # stuck at its limit, or somebody else turns it
            return
        self.moved[axis] += abs(way) * part_new
        believe = min(0.4, self.LEARN * seconds)
        off = max(-0.7, min(0.7, math.log(way / due)))
        t = self.table[axis]
        for i, part in enumerate(share):
            # What is wrong with one speed is partly wrong with all of them.
            t[i] = min(400.0, max(1e-3, t[i] * math.exp(believe * off * (0.35 + 0.65 * part / due))))
        for i in range(1, len(t)):
            t[i] = max(t[i], t[i - 1] * 1.001)

    def save(self):
        return {"steps": list(self.steps), "measured": self.sensed, "delay": round(self.delay, 3),
                "pan": [v * self.sign[0] for v in self.table[0]],
                "tilt": [v * self.sign[1] for v in self.table[1]]}

    @classmethod
    def measure(cls, camera, report=lambda part: None, stop=lambda: False):
        """Swing the camera gently around where it points now, and time it."""
        start = camera.read()
        pan, tilt, way = [], [], 1
        try:
            for i, step in enumerate(STEPS):
                report(i / len(STEPS))
                if stop():
                    raise CameraError("Stopped.")
                camera.drive(step * way, step * way)
                time.sleep(0.25)                     # up to speed
                a, t1 = camera.read(), time.monotonic()
                fast = abs(pan[-1]) * 1.6 if pan else 0.1
                time.sleep(min(1.2, max(0.15, 7 / max(fast, 0.1))))
                b, t2 = camera.read(), time.monotonic()
                camera.drive(0, 0)
                pan.append((b[0] - a[0]) / (t2 - t1) * way)
                tilt.append((b[1] - a[1]) / (t2 - t1) * way)
                time.sleep(0.2)
                here = camera.read()                 # head back towards the start next time
                way = -1 if (here[0] - start[0]) * (pan[-1] or 1) > 0 else 1
        finally:
            camera.stop()
        if abs(pan[-1]) < 1 or abs(tilt[-1]) < 1:
            raise CameraError("The camera barely moved. Point it somewhere it can turn freely "
                              "and try again.")
        return cls(list(STEPS), pan, tilt, True)
