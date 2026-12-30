"""Finds people on a stage in the lidar's readings, and keeps track of each of them.

Everything is in metres as seen from the lidar at the front edge: x to the right as the
audience sees it, y upstage. Whatever was there when the stage was empty is ignored.
"""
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
    LATELY = 0.126           # seconds that count for noticing that they slow down
    GRACE = 0.0             # and how much slower than usual still is no slowing down
    WEIGH = 10.0              # how much one turn of the lidar counts against what was believed
    STAY = 0.034             # metres that a trunk strays from its pace within a tenth of a second
    LEAP = 0.20              # and when it does something sudden,
    RARE = 0.473             # which happens this often
    DOUBT = 3.0              # and with an arm out, when much looks like a trunk
    SHY = 0.1                # but with an arm out, what looks sudden is mostly the arm
    WALK = 0.4               # m/s: from here on they surely walk
    REACH = 0.5              # metres: wider than this, an arm is out
    HIDDEN = 0.35             # what a reading in front of the trunk counts
    THROUGH = 2.0            # what one behind its surface counts against it
    CALM = 0.5               # how much of the pace to expect of someone who hardly moves

    PUSH = 8.72              # m/s2: how suddenly people speed up or turn
    JOLT = 11.2               # how much less it then trusts what it knew
    ODD = 6.0                # how unlikely a reading is before it means a change of pace
    BLUR = 0.1               # metres: how far off one measurement is. Legs swing.

    def __init__(self, number, spot, when):
        self.number, self.when = number, when
        self.x = np.array([*spot, 0.0, 0.0])
        self.P = np.diag([0.1, 0.1, 1.0, 1.0]) ** 2
        self.seen, self.last, self.born = 1, when, when
        self.sure = False
        self.wide = 0.3              # the widest part that is usually seen of them
        self.armed = 0.0             # 0 to 1: whether they stand there with an arm out
        self.steps = []              # where they were seen lately: (when, spot)
        self.belief, self.weighed = None, when       # where their trunk may be
        self.beside = None           # whom they first appeared right next to

    def go(self, when):
        t = max(0.0, when - self.when)
        F = np.eye(4)
        F[0, 2] = F[1, 3] = t
        q = self.PUSH ** 2
        Q = np.zeros((4, 4))
        for k in (0, 1):
            Q[k, k], Q[k, k + 2], Q[k + 2, k], Q[k + 2, k + 2] = \
                q * t ** 4 / 4, q * t ** 3 / 2, q * t ** 3 / 2, q * t * t
        if when - self.last > 0.35:                  # out of sight: they rarely keep walking
            F[2, 2] = F[3, 3] = np.exp(-t / 0.4)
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
        v, size = self.x[2:], float(np.hypot(*self.x[2:]))
        late = [s for s in self.steps if self.when - s[0] < self.LATELY + 0.05]
        if size < 0.2 or len(late) < 2 or late[-1][0] - late[0][0] < 0.05:
            return v
        way = float((late[-1][1] - late[0][1]) @ v) / size / (late[-1][0] - late[0][0])
        return v * min(1.0, max(0.0, way / size + self.GRACE))


class Tracker:
    KEEP = 2.5               # seconds that someone may be hidden

    def __init__(self):
        self.background = None
        self.zone = []               # the corners of the stage. Empty: everywhere
        self.ignore = []             # areas in it that don't count, each a list of corners
        self.everywhere = False      # look outside the zone too, while its edge is being walked
        self.people = []
        self.target = None           # the number of who is followed
        self.where = None            # the last place of the target
        self.lost_since = None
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
            xy = xy[inside(xy, self.zone)]
        for area in self.ignore:
            xy = xy[~inside(xy, area)]
        return xy

    def add(self, turn, when):
        """Take in one turn of the lidar. Returns the readings on people."""
        xy = self.readings(turn)
        for p in self.people:
            p.go(when)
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
                self.count += 1
                self.people.append(new)
        for p in self.people:
            if p.seen >= 6 and p.when - p.born > 0.4:
                p.sure = True
        self.people = [p for p in self.people
                       if when - p.last < (self.KEEP if p.sure else 0.35)]
        self._choose(when)
        return xy

    def _choose(self, when):
        sure = [p for p in self.people if p.sure]
        mine = next((p for p in sure if p.number == self.target), None)
        if mine and when - mine.last > 0.25:
            # Someone who appears after they vanished is them: right there at once, and further off
            # if nobody else turned up.
            gone = when - mine.last
            new = [p for p in self.people if p is not mine and when - p.last < 0.15 and p.seen >= 2
                   and (p.born >= mine.last - 0.3 or p.beside == mine.number)]
            new.sort(key=lambda p: np.hypot(*(p.spot - mine.spot)))
            away = np.hypot(*(new[0].spot - mine.spot)) if new else 99
            if away < 0.8 + 1.2 * min(gone, 1.5) or len(new) == 1 and new[0].seen >= 4 and away < 1.5 + 2.5 * gone:
                self.people = [q for q in self.people if q is not mine]
                new[0].number, new[0].sure, mine = mine.number, True, new[0]
        if mine:
            self.where = mine.spot.copy()
            self.lost_since = None if when - mine.last < 0.35 else self.lost_since or when
            return
        if self.target is not None and self.lost_since is None:
            self.lost_since = when
        there = [p for p in sure if when - p.last < 0.35]
        if self.target is not None and self.where is not None:
            # Lost: whoever turns up close to where they vanished is taken to be them.
            close = [p for p in there if np.hypot(*(p.spot - self.where))
                     < 1.2 + 0.8 * min(when - self.lost_since, 4)]
            if len(close) == 1:
                self.follow(close[0].number)
                return
        if self.auto and len(there) == 1 and (self.target is None or when - self.lost_since > 1):
            self.follow(there[0].number)

    def follow(self, number):
        self.target, self.lost_since = number, None
        p = self.followed
        if p:
            self.where = p.spot.copy()

    @property
    def followed(self):
        return next((p for p in self.people if p.number == self.target), None)
