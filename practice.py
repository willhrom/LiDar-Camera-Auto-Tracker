"""A made-up stage with people on it, for trying everything without a lidar or a camera."""
import math
import time

import numpy as np

from lidar import _Source

WALLS = [((-5.2, -0.4), (-5.2, 6.0)), ((-5.2, 6.0), (5.2, 6.0)), ((5.2, 6.0), (5.2, -0.4)),
         ((-3.0, 2.2), (-2.4, 2.2)), ((-2.4, 2.2), (-2.4, 2.6)), ((-2.4, 2.6), (-3.0, 2.6)),
         ((-3.0, 2.6), (-3.0, 2.2)), ((1.8, 4.4), (3.9, 4.4)), ((1.8, 4.4), (1.8, 6.0)),
         ((3.9, 4.4), (3.9, 6.0))]
# The speaker's round: (seconds to get there, then to stay, x, y)
ROUND = [(0, 3, 0.0, 2.0), (4, 5, 3.0, 2.4), (6, 2, -1.2, 1.6), (3, 6, -1.0, 3.2),
         (7, 3, 3.6, 3.4), (5, 4, -3.8, 3.6), (5, 2, 0.0, 2.0)]


def speaker(t):
    """Where the speaker really is t seconds in."""
    total = sum(a + b for a, b, _, _ in ROUND)
    t %= total
    x, y = ROUND[-1][2:]
    for walk, stay, nx, ny in ROUND:
        if t < walk:
            k = t / walk
            k = k * k * (3 - 2 * k)
            return x + (nx - x) * k, y + (ny - y) * k
        t -= walk
        x, y = nx, ny
        if t < stay:                                 # shifting from foot to foot
            return x + 0.05 * math.sin(1.7 * t), y + 0.04 * math.sin(1.1 * t)
        t -= stay
    return x, y


EDGE = np.array([(-2.6, 0.8), (2.6, 0.8), (4.4, 3.0), (4.4, 4.0), (1.2, 5.2), (-3.6, 5.2), (-4.4, 3.0)])


def walker(t):
    """Someone who walks along the edge of a stage that isn't a rectangle."""
    ring = np.concatenate((EDGE, EDGE[:1]))
    long = np.concatenate(([0.0], np.cumsum(np.hypot(*np.diff(ring, axis=0).T))))
    at = min(1.2 * t, long[-1] + 0.5) % long[-1]
    return tuple(float(np.interp(at, long, ring[:, k])) for k in (0, 1))


def helper(t):
    """Someone who crosses behind the speaker now and then, or None."""
    t = (t + 20) % 60
    return (-4.8 + 9.6 * (t - 30) / 9, 5.0) if 30 < t < 39 else None


def turn(began, people=True, rng=np.random.default_rng(0), who=(speaker, helper)):
    """What the lidar sees in one turn that starts at this time: [(angle, mm), ...]."""
    a = np.arange(0, 360, 0.72) + rng.uniform(0, 0.72)
    t = np.radians(a)
    way = np.column_stack((np.sin(t), np.cos(t)))
    far = np.full(len(a), np.inf)
    for (x1, y1), (x2, y2) in WALLS:
        ex, ey = x2 - x1, y2 - y1
        with np.errstate(divide="ignore", invalid="ignore"):
            det = way[:, 0] * ey - way[:, 1] * ex
            r, k = (x1 * ey - y1 * ex) / det, (x1 * way[:, 1] - y1 * way[:, 0]) / det
        ok = (r > 0) & (k >= 0) & (k <= 1)
        far = np.where(ok & (r < far), r, far)
    if people:
        for where in who:
            a0, a1 = where(began), where(began + 0.1)
            if not a0 or not a1:
                continue
            v = np.subtract(a1, a0) / 0.1
            speed = np.hypot(*v)
            ahead = v / speed if speed > 0.05 else np.array([1.0, 0.0])
            side = np.array([-ahead[1], ahead[0]])
            swing = min(speed, 1.4) * 0.22 * math.sin(2 * math.pi * 0.9 * began)
            for s in (1, -1):
                leg = np.array(a0) + side * 0.11 * s + ahead * swing * s
                along = way @ leg
                off = leg @ leg - along ** 2
                hit = (along > 0) & (off < 0.07 ** 2)
                r = along - np.sqrt(np.maximum(0.07 ** 2 - off, 0))
                far = np.where(hit & (r < far), r, far)
    far = far + rng.normal(0, 0.012, len(far))
    ok = np.isfinite(far) & (far < 12) & (rng.random(len(far)) > 0.03)
    return list(zip((a[ok] % 360).tolist(), (far[ok] * 1000).tolist()))


class PracticeLidar(_Source):
    port = "practice"
    walk = None                      # when the walk along the edge began
    empty = False                    # the stage is cleared while it's being learned

    def _run(self):
        self.info, self.status, self.began = "Practice stage", "scanning", time.monotonic()
        while not self._stop.wait(0.1):
            start, walk = self._turn_start or time.monotonic(), self.walk
            self._publish(turn(start - self.began, not self.empty) if walk is None
                          else turn(max(0, start - walk), who=(walker,)))
