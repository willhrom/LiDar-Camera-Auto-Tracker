"""Turns a place on the stage into a camera angle, and steers the camera there smoothly."""
import math

import numpy as np


class Aim:
    """Where the camera stands and how it's turned, worked out from a few known spots."""

    def __init__(self, x, y, turn, pan_way, height, lift, tilt_way, error=0.0):
        self.x, self.y, self.turn, self.pan_way = x, y, turn, pan_way
        self.height, self.lift, self.tilt_way = height, lift, tilt_way
        self.error = error            # degrees that the spots were off, at most

    def angles(self, spot):
        dx, dy = spot[0] - self.x, spot[1] - self.y
        pan = self.pan_way * math.degrees(math.atan2(dx, dy)) + self.turn
        pan = (pan + 180) % 360 - 180
        far = max(math.hypot(dx, dy), 0.3)
        return pan, self.lift - self.tilt_way * math.degrees(math.atan2(self.height, far))

    def rates(self, spot, speed):
        """How fast the angles change for someone there moving like this: degrees a second."""
        t = 0.02
        a, b = self.angles(spot), self.angles((spot[0] + speed[0] * t, spot[1] + speed[1] * t))
        return ((b[0] - a[0] + 180) % 360 - 180) / t, (b[1] - a[1]) / t

    def save(self):
        return [self.x, self.y, self.turn, self.pan_way, self.height, self.lift, self.tilt_way,
                self.error]


def solve(spots):
    """Work out the aim from [(x, y, pan, tilt), ...]. Needs three spots apart, or more."""
    s = np.asarray(spots, float)
    if len(s) < 3:
        raise ValueError("Save at least three spots.")
    wide = np.hypot(*(s[:, None, :2] - s[None, :, :2]).transpose(2, 0, 1)).max()
    if wide < 1.5:
        raise ValueError("The spots are too close together. Spread them over the whole stage.")
    P, pan, tilt = s[:, :2], np.radians(s[:, 2]), s[:, 3]
    middle = P.mean(axis=0)

    def off(cx, cy, way):
        b = np.arctan2(P[:, 0] - cx[..., None], P[:, 1] - cy[..., None])
        d = pan - way * b
        turn = np.arctan2(np.sin(d).mean(axis=-1), np.cos(d).mean(axis=-1))
        return (d - turn[..., None] + np.pi) % (2 * np.pi) - np.pi, turn

    best = None
    for way in (1, -1):
        grid = np.concatenate((-np.geomspace(60, 0.5, 45), np.geomspace(0.5, 60, 45)))
        gx, gy = np.meshgrid(middle[0] + grid, middle[1] + grid, indexing="ij")
        r, _ = off(gx, gy, way)
        # Between equally good places take the nearer one, a bit.
        cost = (r ** 2).sum(axis=-1) + 1e-9 * (gx ** 2 + gy ** 2)
        for k in np.argsort(cost, axis=None)[:6]:
            c = np.array([gx.ravel()[k], gy.ravel()[k]])
            hold = 1e-3
            now, _ = off(c[0:1], c[1:2], way)
            for _ in range(60):
                J = np.stack([(off(c[0:1] + e[0], c[1:2] + e[1], way)[0][0] - now[0]) / 1e-4
                              for e in np.eye(2) * 1e-4], 1)
                H = J.T @ J
                step = np.linalg.solve(H + hold * np.diag(np.diag(H) + 1e-12), -J.T @ now[0])
                new, _ = off(c[0:1] + step[0], c[1:2] + step[1], way)
                if (new ** 2).sum() < (now ** 2).sum():
                    c, now, hold = c + step, new, hold / 3
                else:
                    hold *= 4
                if hold > 1e6:
                    break
            total = float((now ** 2).sum()) + 1e-9 * float(c @ c)
            if best is None or total < best[0]:
                best = total, c, way
    _, c, way = best
    r, turn = off(c[0:1], c[1:2], way)
    far = np.hypot(*(P - c).T)
    # Tilt: the camera's height over what it frames, and how level it stands.
    best = None
    for up in (1, -1):
        for h in np.concatenate((np.linspace(-3, 15, 181),)):
            a = -up * np.degrees(np.arctan2(h, far))
            lift = (tilt - a).mean()
            cost = ((tilt - a - lift) ** 2).sum() + 1e-4 * (abs(lift) + (h - 2) ** 2)
            if best is None or cost < best[0]:
                best = cost, h, lift, up
    _, h, lift, up = best
    wrong_tilt = np.abs(tilt + up * np.degrees(np.arctan2(h, far)) - lift)
    error = max(float(np.degrees(np.abs(r[0])).max()), float(wrong_tilt.max()))
    return Aim(float(c[0]), float(c[1]), float(np.degrees(turn[0])), way, float(h), float(lift), up,
               error)


class Operator:
    """Does what a good camera operator does: small steps don't move the shot, and when it
    does move, it gets going gently, keeps up, and eases to a stop without backing up."""

    GRAB = 1.48               # how firmly it closes the distance, per second
    CATCH = 3.66              # m/s: how much faster than the speaker it may go to catch up
    BACK = 0.33              # m/s: how fast it drifts back after sliding past. Not noticeable
    PUSH = 4.92               # m/s2: how fast it gets going and slows down
    FIRM = 10.18               # how firmly it takes on the pace it wants, per second
    SOFT = 60              # m/s3: how softly every push begins and ends
    HURRY = 3.7              # how much of that it gives up to catch up with someone far off
    LOOSE = 0.15             # metres: how much more it lets pass while an arm is out
    SOON = 0.34               # seconds: how early it goes along with someone who walks off
    STRIDE = 0.025           # seconds: how finely it works out the way
    CALM = 0.26              # m/s: slower than this counts as standing

    def __init__(self):
        self.slack = 0.25            # metres they may move before the shot does
        self.ease = 0.28              # seconds. More is calmer, and further behind
        self.lead = -0.03            # seconds that it looks ahead, or trails by if below 0. Trailing a
                                     # little is what keeps it from sliding past
        self.reset(None)

    def reset(self, spot):
        self.spot = None if spot is None else np.array(spot, float)
        self.speed, self.push = np.zeros(2), np.zeros(2)
        self.anchor, self.moving, self.rest = self.spot, False, 0.0

    def settle(self):
        """Stop moving, from whatever speed it has, and stay there."""
        self.moving, self.rest = False, 0.0
        self.anchor = self.spot + self.speed * self.ease / 3

    def step(self, spot, speed, age, t, armed=0.0):
        """Where the shot should be now, given where they are. Returns (spot, speed).

        age: how many seconds ago they were there; t: how many have passed since the last step.
        armed: whether they stand there with an arm out, 0 to 1. That can look like a step."""
        # In strides so small that it goes the same way however busy the computer is. One big
        # stride would shoot past, and the next one back again.
        n = max(1, math.ceil(t / self.STRIDE))
        for k in range(n):
            self._stride(spot, speed, age - t * (n - 1 - k) / n, t / n, armed)
        return self.spot, self.speed

    def _stride(self, spot, speed, age, t, armed):
        speed = np.asarray(speed, float)
        quick = float(np.hypot(*speed))
        goal = np.asarray(spot, float) + speed * min(age + self.lead, 0.6)
        if self.spot is None:
            self.reset(goal)
        if not self.moving:
            # Off they go: don't wait until they've left if they are clearly walking.
            soon = goal - self.anchor + speed * (self.SOON if quick > 0.5 + 0.4 * armed else 0.0)
            if max(np.hypot(*(goal - self.anchor)), np.hypot(*soon)) > self.slack + self.LOOSE * armed:
                self.moving = True
        want = np.zeros(2)
        if self.moving:
            left = goal - self.spot
            far = float(np.hypot(*left))
            standing = quick < self.CALM
            self.rest = self.rest + t if standing and far < max(0.06, 0.3 * self.slack) else 0.0
            if self.rest > 0.15:
                self.settle()
            else:
                pace = np.zeros(2) if standing else speed
                # Never close in faster than it can still brake for.
                close = min(self.GRAB * far, math.sqrt(self.PUSH * far * 0.7), self.CATCH)
                if standing and left @ self.speed <= 0:
                    close = min(close, self.BACK)
                want = pace + left * (close / max(far, 1e-6))
        calm, off = 0.35 / max(self.ease, 0.1), float(np.hypot(*(goal - self.spot))) if self.moving else 0.0
        push = (want - self.speed) * self.FIRM * calm
        size, most = float(np.hypot(*push)), (self.PUSH + self.HURRY * max(0.0, off - 0.5)) * calm
        if size > most:
            push *= most / size
        # The push itself comes and goes gently, or one would see every start and stop. The further
        # off they are, the less that matters.
        turn = push - self.push
        size, most = float(np.hypot(*turn)), (self.SOFT + self.HURRY * 12 * off) * calm * calm * t
        if size > most:
            turn *= most / size
        self.push = self.push + turn
        self.speed = self.speed + self.push * t
        self.spot = self.spot + self.speed * t


class Steer:
    """Turns wanted angles into speeds, using where the camera says it is."""

    GAIN = 2.0               # how eagerly it corrects, per second. Less for a camera that answers late
    PATIENT = 1.0            # how much of the camera's delay it allows for
    RUSH = 0.7               # and how much of it is made up for by asking earlier
    TOP = 45.0               # degrees a second, never faster

    def __init__(self, speeds):
        self.speeds = speeds
        self.resting = [True, True]
        self.last = None
        self.gap = 0.0                       # seconds between two looks lately
        self.asked, self.clock = [], 0.0     # where it was to point, and when

    def _due(self, want):
        """Where the camera should point by now. It always answers a bit late, and taking that for
        being behind would only make it rush, and then slide past."""
        self.asked = [a for a in self.asked if self.clock - a[0] < 1.0] + [(self.clock, tuple(want))]
        when = self.clock - self.speeds.delay * self.PATIENT
        if when <= self.asked[0][0]:
            return self.asked[0][1]
        for (a, x), (b, y) in zip(self.asked, self.asked[1:]):
            if a <= when <= b:
                k = (when - a) / max(b - a, 1e-9)
                return tuple(p + ((q - p + 180) % 360 - 180) * k for p, q in zip(x, y))
        return self.asked[-1][1]

    def steps(self, want, rates, at, t=0.0):
        out = []
        self.clock += t
        want = self._due(want)
        late = self.speeds.delay
        # On a busy computer it looks less often. Then it has to correct more carefully, too.
        self.gap = max(t, 0.9 * self.gap)
        eager, ahead = min(self.GAIN, 0.3 / late, 0.45 / (late + self.gap)), min(0.18, max(0.0, self.RUSH * (late - 0.03)))
        # Ask for the speed it will need by the time it gets there.
        gain = [0.0, 0.0] if self.last is None or t < 0.01 else [(r - b) / t for r, b in zip(rates, self.last)]
        self.last = tuple(rates)
        for k in (0, 1):
            off = want[k] - at[k]
            if k == 0:
                off = (off + 180) % 360 - 180
            rate = rates[k] + ahead * max(-40.0, min(40.0, gain[k])) + eager * off
            # At rest it stays at rest, or it would hunt around the right place.
            if self.resting[k] and abs(off) < 0.12 and abs(rates[k]) < 0.10:
                out.append(0)
                continue
            if abs(off) < 0.04 and abs(rates[k]) < 0.05:
                self.resting[k] = True
                out.append(0)
                continue
            self.resting[k] = False
            out.append(self.speeds.step(k, max(-self.TOP, min(self.TOP, rate))))
        return out
