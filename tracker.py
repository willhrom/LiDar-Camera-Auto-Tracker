"""Finds people on a stage in the lidar's readings, and keeps track of each of them.

Everything is in metres as seen from the lidar at the front edge: x to the right as the
audience sees it, y upstage. Whatever was there when the stage was empty is ignored.
"""
import math

import numpy as np

BINS = 720                   # directions that the empty stage is remembered in
FRONT = 0.10                 # readings lie on the near side of a body, this far off its middle
STEP = np.radians(0.72)      # between two readings of the C1
NEAR = 0.60                  # both legs of someone walking stay within this of the person


def to_xy(turn):
    a = np.asarray(turn, float).reshape(-1, 2)
    t, r = np.radians(a[:, 0]), a[:, 1] / 1000
    return np.column_stack((r * np.sin(t), r * np.cos(t)))


def bearing(spot):
    """In which direction the lidar sees a place: 0 to 360 degrees."""
    return float(np.degrees(np.arctan2(spot[0], spot[1])) % 360)


class Background:
    """How far the lidar sees in every direction when nobody is on stage."""

    def __init__(self, far):
        self.far = np.asarray(far, float)            # metres, inf where nothing was seen
        around = np.stack([np.roll(self.far, k) for k in range(-2, 3)])
        self.limit = around.min(axis=0)

    @classmethod
    def learn(cls, turns):
        seen = np.full((len(turns), BINS), np.inf)
        for k, turn in enumerate(turns):
            a = np.asarray(turn, float).reshape(-1, 2)
            np.minimum.at(seen[k], (a[:, 0] / 360 * BINS).astype(int) % BINS, a[:, 1] / 1000)
        # The nearest that was seen more than once in a while. Lone readings are dust.
        rank = max(1, len(turns) // 12)
        return cls(np.sort(seen, axis=0)[rank])

    def new(self, xy):
        """Which readings are clearly in front of the empty stage."""
        r = np.hypot(*xy.T)
        i = (np.degrees(np.arctan2(xy[:, 0], xy[:, 1])) % 360 / 360 * BINS).astype(int) % BINS
        return (r > 0.10) & (r < self.limit[i] - 0.10 - 0.015 * r)

    def moved(self, xy):
        """How much of the empty stage is no longer where it was, 0 to 1."""
        r = np.hypot(*xy.T)
        i = (np.degrees(np.arctan2(xy[:, 0], xy[:, 1])) % 360 / 360 * BINS).astype(int) % BINS
        ok = np.isfinite(self.far[i])
        if ok.sum() < 40:
            return 0.0
        low = np.stack([np.roll(self.far, k) for k in range(-2, 3)])
        low = np.where(np.isfinite(low), low, -1).max(axis=0)[i]
        return float((r > low + 0.15 + 0.02 * r)[ok].mean())    # nearer may be a person


def inside(points, corners):
    """Which points lie within a polygon."""
    points, c = np.asarray(points, float).reshape(-1, 2), np.asarray(corners, float)
    out = np.zeros(len(points), bool)
    x, y = points.T
    for (x1, y1), (x2, y2) in zip(c, np.roll(c, -1, axis=0)):
        cross = (y1 > y) != (y2 > y)
        with np.errstate(divide="ignore", invalid="ignore"):
            out ^= cross & (x < (x2 - x1) * (y - y1) / (y2 - y1) + x1)
    return out


def groups(points, gap):
    """Split points into groups whose members are within gap of another member."""
    n, label = len(points), np.arange(len(points))
    if n == 0:
        return []
    d = np.hypot(*(points[:, None] - points[None]).transpose(2, 0, 1)) < gap
    while True:
        new = np.where(d, label[None], n).min(axis=1)
        if (new == label).all():
            return [np.flatnonzero(label == k) for k in np.unique(label)]
        label = new


def middle(points):
    """The middle of a body: of the trunk if that shows, or halfway between two legs."""
    parts = groups(points, 0.16)
    many = np.array([len(g) for g in parts], float)
    if many.max() >= 3:                              # a trunk. Arms reach out, so leave them
        parts = [g for g, n in zip(parts, many) if n > 0.5 * many.max()]
    # Halfway between the edges, or a side with more readings would pull it over.
    return np.mean([(points[g].min(axis=0) + points[g].max(axis=0)) / 2 for g in parts], axis=0)


CELL, HALF_GRID = 0.04, 17
GRID = np.stack(np.meshgrid(*[np.arange(-HALF_GRID, HALF_GRID + 1) * CELL] * 2, indexing="ij"))


def spread(size):
    """A matrix that blurs one side of the grid."""
    d = (np.arange(2 * HALF_GRID + 1)[:, None] - np.arange(2 * HALF_GRID + 1)) * CELL
    m = np.exp(-(d / max(size, 0.012)) ** 2 / 2)
    return m / m.sum(axis=0)


class Person:
    """One tracked person: where they are and how they move."""

    HALF = 0.14              # metres: half as wide as a trunk
    DEEP = 0.14              # how far off a trunk's surface a reading may be
    LATELY = 0.12           # seconds that count for noticing that they slow down
    GRACE = 0.02             # and how much slower than usual still is no slowing down
    WEIGH = 10.0              # how much one turn of the lidar counts against what was believed
    STAY = 0.048             # metres that a trunk strays from its pace within a tenth of a second
    LEAP = 0.20              # and when it does something sudden,
    RARE = 0.473             # which happens this often
    DOUBT = 3.0              # and with an arm out, when much looks like a trunk
    SHY = 0.1                # but with an arm out, what looks sudden is mostly the arm
    WALK = 0.4               # m/s: from here on they surely walk
    REACH = 0.5              # metres: wider than this, an arm is out
    FADE = 0.4               # seconds in which someone out of sight is thought to come to a stop
    HIDDEN = 0.35             # what a reading in front of the trunk counts
    THROUGH = 2.0            # what one behind its surface counts against it
    CALM = 0.5               # how much of the pace to expect of someone who hardly moves

    PUSH = 8.79              # m/s2: how suddenly people speed up or turn
    QUIET = 7.0              # and how suddenly while nothing hints at it
    STIR = 1.22               # how far off, again and again to the same side, readings have to be to be such a hint
    JOLT = 11.2               # how much less it then trusts what it knew
    ODD = 7.31                # how unlikely a reading is before it means a change of pace
    BLUR = 0.069               # metres: how far off one measurement is. Legs swing.

    def __init__(self, number, spot, when):
        self.number, self.when = number, when
        self.x = np.array([*spot, 0.0, 0.0])
        self.P = np.diag([0.1, 0.1, 1.0, 1.0]) ** 2
        self.seen, self.last, self.born = 1, when, when
        self.sure = False
        self.veiled = -99.0          # when something last stood between them and the lidar
        self.entered = False         # whether they came in over the edge of the stage
        self.behind = None           # whether something stood in between when they vanished
        self.beside_them = 0         # how often they were seen beside the one who is followed
        self.stray = np.zeros(2)     # how far off the latest readings were, and to which side
        self.wide = 0.3              # the widest part that is usually seen of them
        self.armed = 0.0             # 0 to 1: whether they stand there with an arm out
        self.steps = []              # where they were seen lately: (when, spot)
        self.brakes = None           # what tells early that they stop, for the one who is followed
        self.belief, self.weighed = None, when       # where their trunk may be
        self.beside = None           # whom they first appeared right next to

    def go(self, when):
        t = max(0.0, when - self.when)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = t
        # Noise is off to all sides, a change of pace always to the same one.
        stir = min(1.0, max(0.0, float(np.hypot(*self.stray)) / self.STIR - 1))
        q = (self.QUIET + (self.PUSH - self.QUIET) * stir) ** 2 if self.QUIET < self.PUSH else self.PUSH ** 2
        Q = np.zeros((4, 4))
        for k in (0, 1):
            Q[k, k], Q[k, k + 2], Q[k + 2, k], Q[k + 2, k + 2] = \
                q * t ** 4 / 4, q * t ** 3 / 2, q * t ** 3 / 2, q * t * t
        if when - self.last > 0.35:                  # out of sight: they rarely keep walking
            F[2, 2] = F[3, 3] = np.exp(-t / self.FADE)
        self.x, self.P, self.when = F @ self.x, F @ self.P @ F.T + Q, when

    def trunk(self, points):
        """The middle of their trunk. Hands and arms, wherever they reach, don't count.

        It keeps weighing every place where the trunk may be. An arm that comes up can look like
        a trunk too, but the real one has been there all along, and that's not forgotten."""
        parts = groups(points, 0.16)
        wide = max(np.hypot(*np.ptp(points[g], axis=0)) for g in parts)
        self.wide += 0.1 * (wide - self.wide)
        if self.wide < 0.2:                          # low down: these are legs
            self.belief, self.armed = None, 0.0
            return middle(points)
        t = min(max(self.when - self.weighed, 0.02), 0.5)
        # With an arm out while they stand, much looks like a trunk, and what looks sudden is the arm.
        reach = float(np.hypot(*np.ptp(points, axis=0)))
        doubt = min(1.0, max(0.0, (reach - self.REACH) / 0.1)) * max(0.0, 1 - np.hypot(*self.x[2:]) / self.WALK)
        self.armed = max(doubt, self.armed - t / 0.6)
        self.weighed = self.when
        if self.belief is None:
            self.origin = self.x[:2].copy()
            self.belief = np.exp(-(GRID ** 2).sum(axis=0) / (2 * 0.2 ** 2))
        else:
            pace = np.hypot(*self.x[2:])             # arms can fake a slow drift
            self.origin = self.origin + self.x[2:] * t * (1 - (1 - self.CALM) * max(0, 1 - pace / 0.5))
            b, near, far = self.belief, *(spread(size * (t / 0.1) ** 0.5) for size in (self.STAY, self.LEAP))
            rare = self.RARE * (1 + (self.SHY - 1) * doubt)
            self.belief = (1 - rare) * near @ b @ near.T + rare * far @ b @ far.T
        fit = self._fit(points)
        self.belief = self.belief * np.exp((self.WEIGH + (self.DOUBT - self.WEIGH) * doubt) * (fit - fit.max())) + 1e-6
        self.belief /= self.belief.sum()
        k = np.unravel_index(self.belief.argmax(), self.belief.shape)
        top = GRID[:, k[0], k[1]]
        close = self.belief * (((GRID - top[:, None, None]) ** 2).sum(axis=0) < 0.15 ** 2)
        spot = self.origin + (GRID * close).sum(axis=(1, 2)) / close.sum()
        # Keep them in the middle of the grid.
        move = np.round(top / CELL).astype(int)
        if np.abs(move).max() > 3:
            full = np.full_like(self.belief, 1e-7)
            a, b = (slice(max(0, -m), HALF_GRID * 2 + 1 - max(0, m)) for m in move)
            c, d = (slice(max(0, m), HALF_GRID * 2 + 1 - max(0, -m)) for m in move)
            full[a, b] = self.belief[c, d]
            self.belief, self.origin = full, self.origin + move * CELL
        return spot

    def _fit(self, points):
        """How well a trunk at each place of the grid explains the readings: up to 1."""
        far = max(float(np.hypot(*self.origin)), 0.3)
        out = self.origin / far                      # away from the lidar
        side = np.array([out[1], -out[0]])
        rel = points - self.origin
        dx = np.abs((rel @ side)[:, None, None] - np.tensordot(side, GRID, 1))
        dr = (rel @ out)[:, None, None] - np.tensordot(out, GRID, 1) - 0.08 * np.minimum(dx / self.HALF, 1.2) ** 2
        there = np.clip((self.HALF + 0.05 - dx) / 0.08, 0, 1)
        fits = np.exp(-(dr / self.DEEP) ** 2 / 2)
        # An arm in front may hide the trunk. But nothing can be seen through it.
        fits = there * np.where(dr < 0, np.maximum(fits, self.HIDDEN), fits - self.THROUGH * np.clip(dr / self.DEEP - 1, 0, 1))
        due = max(2.0, 2 * self.HALF / max(far * STEP, 0.02))
        return np.clip(fits.sum(axis=0) / due, -1, 1)

    def see(self, spot, count):
        self.steps = [s for s in self.steps if self.when - s[0] < 0.45] + [(self.when, np.array(spot, float))]
        R = np.eye(2) * (self.BLUR ** 2) * (1 + 3 / max(count, 1))
        off = np.asarray(spot) - self.x[:2]
        S = self.P[:2, :2] + R
        odd = float(off @ np.linalg.solve(S, off))
        self.stray = 0.5 * self.stray + off / math.sqrt(S[0, 0] * S[1, 1]) ** 0.5
        if odd > self.ODD:                           # a sudden stop or turn: trust it less
            self.P = self.P * min(odd / self.ODD, self.JOLT)
            S = self.P[:2, :2] + R
        K = self.P[:, :2] @ np.linalg.inv(S)
        self.x = self.x + K @ (np.asarray(spot) - self.x[:2])
        self.P = self.P - K @ self.P[:2]
        speed = np.hypot(*self.x[2:])
        if speed > 5:
            self.x[2:] *= 5 / speed
        self.seen += 1
        self.last = self.when

    @property
    def spot(self):
        return self.x[:2]

    @property
    def speed(self):
        return self.x[2:]

    @property
    def pace(self):
        """Their speed, but quick to notice that they slow down. The shot would slide past them."""
        if self.brakes is not None and self.brakes.speed is not None:
            return self.brakes.speed
        v, size = self.x[2:], float(np.hypot(*self.x[2:]))
        late = [s for s in self.steps if self.when - s[0] < self.LATELY + 0.05]
        if size < 0.2 or len(late) < 2 or late[-1][0] - late[0][0] < 0.05:
            return v
        way = float((late[-1][1] - late[0][1]) @ v) / size / (late[-1][0] - late[0][0])
        return v * min(1.0, max(0.0, 1 - (1 - way / size - self.GRACE) / (1 - self.GRACE)))

    @property
    def slowing(self):
        """How much speed they lose every second."""
        return self.brakes.slowing if self.brakes is not None and self.brakes.speed is not None else 0.0


def edge(points, corners):
    """How far places are from the outline of an area."""
    a = np.asarray(corners, float)
    b = np.roll(a, -1, axis=0) - a
    rel = points[:, None] - a[None]
    k = np.clip((rel * b).sum(axis=2) / np.maximum((b * b).sum(axis=1), 1e-9), 0, 1)
    return np.hypot(*(rel - k[..., None] * b).transpose(2, 0, 1)).min(axis=1)


class Brakes:
    """Notices early that someone is about to stop, and learns how they do that.

    With every reading it weighs how well their last steps fit "they walk on" and "they began to
    brake then, and will stand there". How abruptly somebody stops is a habit. After every stop, the
    ways that explained it best count for more."""
    WAYS = (0.3, 0.45, 0.65, 0.95)       # seconds from walking to standing
    SPAN = 0.75                          # seconds of steps that it looks at
    NOISE = 0.016                        # metres that a reading is off
    LIKELY = 0.6                         # how much it expects a stop, all ways and moments together
    DOUBT = 0.3                          # from which odds on it acts on that
    TRUST = 0.65                         # and from which on fully
    LEARN = 0.25                         # how much one stop changes what it expects

    def __init__(self, habits=None):
        self.habits = np.array(habits if habits is not None else [0.25] * len(self.WAYS), float)
        self.steps, self.stops, self.found = [], 0, None
        self.odds, self.speed, self.slowing = 0.0, None, 0.0

    def clear(self):
        self.steps, self.odds, self.speed, self.slowing, self.found = [], 0.0, None, 0.0, None

    def see(self, when, spot, speed):
        """speed: how fast they seem to walk."""
        self.odds, self.speed, self.slowing = 0.0, None, 0.0
        quick = float(np.hypot(*speed))
        if self.steps and when - self.steps[-1][0] > 0.35:
            self.steps, self.found = [], None
        stands = quick < 0.3
        if stands and not self.steps:
            return
        self.steps = [s for s in self.steps if when - s[0] < self.SPAN] + [(when, np.array(spot, float))]
        if len(self.steps) >= 5:
            self._weigh(when)
        if stands:                                   # that's how they did it
            if self.found is not None:
                self.habits = self.habits * (1 - self.LEARN) + self.LEARN * self.found
                self.stops += 1
            self.clear()

    def _weigh(self, when):
        t = np.array([s[0] for s in self.steps]) - when
        at = np.array([s[1] for s in self.steps])
        began = np.arange(0.05, min(0.75, -t[0] - 0.15), 0.07)
        # Along their way they get as far as this, in seconds of walking on.
        far, now, slow, odds, way = [t], [1.0], [0.0], [1 - self.LIKELY], [-1]
        for k, long in enumerate(self.WAYS):
            for b in began:
                u = np.clip(t + b, 0, long)
                far.append(np.minimum(t, -b) + u - u * u / (2 * long))
                now.append(max(0.0, 1 - b / long))
                slow.append(1 / long if b < long else 0.0)
                odds.append(self.LIKELY * self.habits[k] / max(1, len(began)))
                way.append(k)
        far, now, slow, way = np.array(far), np.array(now), np.array(slow), np.array(way)
        mid, home = far.mean(axis=1, keepdims=True), at.mean(axis=0)
        size = ((far - mid) ** 2).sum(axis=1)
        v = (far - mid) @ (at - home) / size[:, None]
        off = ((at - home) ** 2).sum() - (v * v).sum(axis=1) * size
        best = off.min()
        if best / (2 * len(t) - 4) > (2.2 * self.NOISE) ** 2:
            return                                   # they turn, or do something else altogether
        fit = np.array(odds) * np.exp(-(off - best) / (2 * self.NOISE ** 2))
        fit /= fit.sum()
        self.odds = float(1 - fit[0])
        # A mere suspicion doesn't count, or the shot would always hold back a little.
        sure = min(1.0, max(0.0, (self.odds - self.DOUBT) / (self.TRUST - self.DOUBT)))
        fit = fit * sure / max(self.odds, 1e-9)
        fit[0] = 1 - sure
        self.speed = fit @ (v * now[:, None])
        self.slowing = float(fit @ (np.hypot(*v.T) * slow))          # m/s lost every second
        if self.odds < self.DOUBT:
            self.found = None                        # they walk on after all
        elif self.odds > 0.7:
            found = np.array([fit[way == k].sum() for k in range(len(self.WAYS))])
            self.found = found / found.sum()


class Tracker:
    KEEP = 2.5               # seconds that someone may be out of sight
    BRAKING = True
    BEHIND = 20.0            # and while something stands between them and the lidar
    OVER = 0.9               # metres that the one who is followed may step over the edge of the stage
    PACE = 2.2               # m/s: how fast someone may get away while they aren't seen
    KNOWN = 5                # turns of the lidar that somebody was seen beside them, to be somebody else
    OTHERS = 8.0             # seconds until somebody who was there beside them is taken instead

    def __init__(self):
        self.background = None
        self.zone = []               # the corners of the stage. Empty: everywhere
        self.ignore = []             # areas in it that don't count, each a list of corners
        self.everywhere = False      # look outside the zone too, while its edge is being walked
        self.people = []
        self.target = None           # the number of who is followed
        self.where = None            # the last place of the target
        self.lost_since = None
        self.brakes, self.braking = Brakes(), None       # and for whom it is right now
        self.guess = None            # after a guess: (where they were lost, when)
        self.auto = True             # take whoever is there when nobody is chosen
        self.count = 0

    def readings(self, turn):
        """The readings that may be people."""
        xy = to_xy(turn)
        if self.background is None or not len(xy):
            return np.empty((0, 2))
        xy = xy[self.background.new(xy)]
        r = np.maximum(np.hypot(*xy.T), 1e-6)[:, None]
        xy = xy * (1 + FRONT / r)
        if self.everywhere:
            return xy
        if len(self.zone) > 2:
            on = inside(xy, self.zone)
            p = self.followed                        # a step over the edge doesn't make them someone else
            if p is not None and p.sure and not on.all():
                on |= (np.hypot(*(xy - p.spot).T) < 0.7) & (edge(xy, self.zone) < self.OVER)
            xy = xy[on]
        for area in self.ignore:
            xy = xy[~inside(xy, area)]
        return xy

    def add(self, turn, when):
        """Take in one turn of the lidar. Returns the readings on people."""
        for p in self.people:
            p.go(when)
        xy = self.readings(turn)
        free = np.ones(len(xy), bool)
        if len(xy) and self.people:
            spots = np.stack([p.spot for p in self.people])
            gap = np.hypot(*(xy[:, None] - spots[None]).transpose(2, 0, 1))
            # Someone long out of sight may come back a bit further off.
            reach = np.array([NEAR + min(0.5, 0.3 * (when - p.last)) if p.sure else NEAR
                              for p in self.people])
            who = np.where(gap < reach, gap / reach, 9).argmin(axis=1)
            near = (gap < reach).any(axis=1)
            # An arm in reach and a trunk just out of it, after a sudden stop, are still one person.
            for g in groups(xy, 0.30):
                own = set(who[g][near[g]].tolist())
                if len(own) == 1:
                    k = own.pop()
                    g = g[gap[g, k] < 1.2]
                    who[g], near[g] = k, True
            for k, p in enumerate(self.people):
                mine = near & (who == k)
                if mine.any():
                    p.see(p.trunk(xy[mine]), mine.sum())
                    free &= ~mine
        left = xy[free]
        for g in groups(left, 0.45):
            if len(g) >= 2:
                new = Person(self.count + 1, left[g].mean(axis=0), when)
                new.beside = next((p.number for p in self.people if p.sure
                                   and np.hypot(*(p.spot - new.spot)) < 1.1), None)
                if new.beside and np.hypot(*np.ptp(left[g], axis=0)) < 0.22:
                    continue                         # a hand of theirs
                new.entered = len(self.zone) > 2 and edge(new.spot[None], self.zone)[0] < 0.8
                self.count += 1
                self.people.append(new)
        for p in self.people:
            if p.seen >= 6 and p.when - p.born > 0.4:
                p.sure = True
        mine = self.followed
        if mine and when - mine.last > 0.01:
            veiled = self._blocked(turn, mine.spot)
            mine.behind = veiled if mine.behind is None else mine.behind
            if veiled:
                mine.veiled = when
        elif mine:
            mine.behind = None
        if mine and mine.sure and when - mine.last < 0.15:
            for p in self.people:                    # seen both at once: that one is somebody else
                if p is not mine and p.sure and when - p.last < 0.15 and np.hypot(*(p.spot - mine.spot)) > 0.7:
                    p.beside_them += 1
        self.people = [p for p in self.people
                       if when - p.last < (0.35 if not p.sure else self.BEHIND if when - p.veiled < self.KEEP
                                           else self.KEEP)]
        self._choose(when)
        p = self.followed
        if self.BRAKING and p is not None and p.sure:
            if self.braking is not p:
                self.brakes.clear()
                if self.braking is not None:
                    self.braking.brakes = None
                p.brakes, self.braking = self.brakes, p
            if when - p.last < 0.01 and p.steps:
                self.brakes.see(when, p.steps[-1][1], p.x[2:])
            elif when - p.last > 0.25:
                self.brakes.clear()
        return xy

    @staticmethod
    def _blocked(turn, spot):
        """Whether something stands between the lidar and this place."""
        far = float(np.hypot(*spot))
        a = np.array(turn, float).reshape(-1, 2)
        a = a[a[:, 1] > 0]
        off = np.abs((a[:, 0] - bearing(spot) + 180) % 360 - 180)
        there = a[off < max(1.0, math.degrees(0.16 / max(far, 0.3)))][:, 1] / 1000
        return len(there) > 0 and bool((there < far - 0.35).mean() > 0.4)

    def _become(self, mine, p):
        """This one is who we follow, under a new number."""
        self.people = [q for q in self.people if q is not mine]
        p.number, p.sure, p.beside_them = mine.number, True, 0
        return p

    def _choose(self, when):
        sure = [p for p in self.people if p.sure]
        mine = next((p for p in sure if p.number == self.target), None)
        if mine and when - mine.last > 0.25:
            # Someone who appears after they vanished is them, if they can have got there.
            gone = when - mine.last
            new = [p for p in self.people if p is not mine and when - p.last < 0.15 and p.seen >= 2
                   and p.beside_them < self.KNOWN and (p.born >= mine.last - 0.3 or p.beside == mine.number)]
            new.sort(key=lambda p: np.hypot(*(p.spot - mine.spot)))
            if new:
                p, away = new[0], np.hypot(*(new[0].spot - mine.spot))
                near = away < 0.8 + 1.2 * min(gone, 1.5)
                walked = away < 0.8 + self.PACE * min(gone, 2.5) and p.seen >= 4 and len(new) == 1
                # Further off, whoever came in and stands in the way isn't who is hidden behind them.
                if near or walked and not (mine.behind and p.entered and np.hypot(*p.spot) < np.hypot(*mine.spot) - 0.35):
                    if away > 1:
                        self.guess = mine.spot.copy(), when
                    mine = self._become(mine, p)
        if mine and self.guess:
            # It was a guess. If someone turns up right where they vanished, that's them after all.
            place, at = self.guess
            if when - at > 10:
                self.guess = None
            elif np.hypot(*(mine.spot - place)) > 1.0:
                back = [p for p in self.people if p is not mine and p.born > at - 0.3 and p.seen >= 4
                        and when - p.last < 0.15 and np.hypot(*(p.spot - place)) < 0.7]
                if len(back) == 1:
                    self.count += 1
                    old, mine.number, mine.beside_them = mine.number, self.count, self.KNOWN
                    mine, self.guess = back[0], None
                    mine.number, mine.sure, mine.beside_them = old, True, 0
        if mine:
            self.where = mine.spot.copy()
            self.lost_since = None if when - mine.last < 0.35 else self.lost_since or when
            return
        if self.target is not None and self.lost_since is None:
            self.lost_since = when
        there = [p for p in sure if when - p.last < 0.35]
        if not there and self.target is not None:    # nobody else around: no need to wait and see
            there = [p for p in self.people if p.seen >= 3 and when - p.last < 0.05]
        gone = 99 if self.target is None else when - self.lost_since
        if self.target is not None and gone < self.OTHERS:
            there = [p for p in there if p.beside_them < self.KNOWN]
        if self.target is not None and self.where is not None:
            # Lost: whoever turns up close to where they vanished is taken to be them.
            close = [p for p in there if np.hypot(*(p.spot - self.where)) < 1.2 + 0.8 * min(gone, 4)]
            if len(close) == 1:
                close[0].sure = True
                self.follow(close[0].number)
                return
        if self.auto and len(there) == 1 and gone > 1:
            there[0].sure = True
            self.follow(there[0].number)

    def follow(self, number):
        self.target, self.lost_since, self.guess = number, None, None
        p = self.followed
        if p:
            p.beside_them = 0
            self.where = p.spot.copy()

    @property
    def followed(self):
        return next((p for p in self.people if p.number == self.target), None)
