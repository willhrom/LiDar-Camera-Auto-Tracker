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

    GRAB = 1.7               # how firmly it closes the distance, per second
    CATCH = 2.6              # m/s: how much faster than the speaker it may go to catch up
    BACK = 0.23              # m/s: how fast it drifts back after sliding past. Not noticeable
    PUSH = 3.9               # m/s2: how fast it gets going and slows down
    SOON = 0.28               # seconds: how early it goes along with someone who walks off
    CALM = 0.34              # m/s: slower than this counts as standing

    def __init__(self):
        self.slack = 0.35            # metres they may move before the shot does
        self.ease = 0.35              # seconds. More is calmer, and further behind
        self.lead = 0.04             # seconds that lidar and camera are late together
        self.reset(None)

    def reset(self, spot):
        self.spot = None if spot is None else np.array(spot, float)
        self.speed = np.zeros(2)
        self.anchor, self.moving, self.rest = self.spot, False, 0.0

    def settle(self):
        """Stop moving, from whatever speed it has, and stay there."""
        self.moving, self.rest = False, 0.0
        self.anchor = self.spot + self.speed * self.ease / 3

    def step(self, spot, speed, age, t):
        """Where the shot should be now, given where they are. Returns (spot, speed)."""
        speed = np.asarray(speed, float)
        quick = float(np.hypot(*speed))
        goal = np.asarray(spot, float) + speed * min(age + self.lead, 0.6)
        if self.spot is None:
            self.reset(goal)
        if not self.moving:
            # Off they go: don't wait until they've left if they are clearly walking.
            soon = goal - self.anchor + speed * (self.SOON if quick > 0.5 else 0.0)
            if max(np.hypot(*(goal - self.anchor)), np.hypot(*soon)) > self.slack:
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
                close = min(self.GRAB * far, math.sqrt(self.PUSH * far), self.CATCH)
                if standing and left @ self.speed <= 0:
                    close = min(close, self.BACK)
                want = pace + left * (close / max(far, 1e-6))
        push = (want - self.speed) * 3 / max(self.ease, 0.1)
        size, most = float(np.hypot(*push)), self.PUSH * 0.6 / max(self.ease, 0.1)
        if size > most:
            push *= most / size
        self.speed = self.speed + push * t
        self.spot = self.spot + self.speed * t
        return self.spot, self.speed


class Steer:
    """Turns wanted angles into speeds, using where the camera says it is."""

    GAIN = 2.0               # how eagerly it corrects, per second. Less for a camera that answers late
    TOP = 45.0               # degrees a second, never faster

    def __init__(self, speeds):
        self.speeds = speeds
        self.resting = [True, True]
        self.last = None

    def steps(self, want, rates, at, t=0.0):
        out = []
        late = self.speeds.delay
        eager, ahead = min(self.GAIN, 0.3 / late), min(0.18, max(0.02, 0.8 * (late - 0.03)))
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
