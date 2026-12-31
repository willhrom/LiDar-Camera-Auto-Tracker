"""Twenty made-up shows to tune against, run much faster than real time.

They use the app's own tracking and steering, on a stage 30 by 20 feet, with the lidar in
a front corner at chest height, over the table, and the camera 60 feet from the edge,
framing a speaker from the chest up.
    python3 shows.py            how well each show goes
"""
import math
import sys

import numpy as np

import aim
import camera
import rig
import tracker

FT = 0.3048
CAMERA = (1.0, -60 * FT, 2.2)            # x, y, and height over what it frames
LIDAR = (-4.9, 3.05)                     # halfway up the side, on the audience's left
ZONE = [(-4.5, 0.1), (4.5, 0.1), (4.5, 6.0), (-4.5, 6.0)]
HEIGHT = 0.95                            # of the lidar above the stage
FRAME = 4 * FT                           # how wide the shot is where the speaker stands
LECTERN = [((-1.9, 1.4), (-1.3, 1.4)), ((-1.3, 1.4), (-1.3, 1.8)), ((-1.3, 1.8), (-1.9, 1.8)),
           ((-1.9, 1.8), (-1.9, 1.4))]
WALLS = [((-5.4, -0.2), (-5.4, 6.8)), ((-5.4, 6.8), (5.4, 6.8)), ((5.4, 6.8), (5.4, -0.2))]


class Walk:
    """A path through places: (x, y, metres a second to get there, seconds to stay)."""

    abrupt = None            # seconds in which they stop. None: now this way, now that

    def __init__(self, start, legs, sway=0.05, seed=0, begin=0.0):
        habit = np.random.default_rng(seed + 1)
        self.parts, at, t = [], np.array(start, float), begin
        self.sway, self.phase = sway, np.random.default_rng(seed).uniform(0, 6, 4)
        self.begin = begin
        for x, y, speed, stay in legs:
            to = np.array([x, y], float)
            far = np.hypot(*(to - at))
            if far > 0.01:
                # Gets going and stops within about half a second, one more abruptly than the other.
                ramp = min(self.abrupt or habit.uniform(0.3, 0.9), far / speed)
                took = far / speed + ramp
                self.parts.append((t, took, ramp, at, to))
                t += took
            self.parts.append((t, stay, 0, to, to))
            t, at = t + stay, to
        self.end = t

    def at(self, t):
        if t < self.begin or t > self.end:
            return None
        for began, took, ramp, a, b in reversed(self.parts):
            if t >= began:
                if ramp:
                    s, v = min(t - began, took), 1 / (took - ramp)
                    k = v * s * s / 2 / ramp if s < ramp else \
                        1 - v * (took - s) ** 2 / 2 / ramp if s > took - ramp else v * (s - ramp / 2)
                    return a + (b - a) * k
                p = self.phase
                return a + self.sway * np.array([math.sin(1.3 * t + p[0]) + 0.5 * math.sin(2.9 * t + p[1]),
                                                 0.7 * math.sin(0.9 * t + p[2])])
        return None


def pacing(speed, stay, n=8, y=2.2):
    return [((2.8 if k % 2 else -0.6), y + 0.5 * (k % 3), speed, stay) for k in range(n)]


def shows(seed=0):
    r = np.random.default_rng(seed)
    j = lambda v, by=0.25: v * r.uniform(1 - by, 1 + by)
    W = lambda legs, start=(0.5, 2.2), **k: Walk(start, [(x + r.normal(0, 0.15), y + r.normal(0, 0.15), j(v), j(s) if s else 0)
                                                         for x, y, v, s in legs], seed=int(r.integers(1e6)), **k)
    talk = [(1.8, 2.4, 0.9, 5), (0.2, 1.6, 0.7, 6), (-0.6, 3.0, 1.0, 4), (2.9, 2.0, 1.2, 6), (1.0, 2.6, 0.8, 5)]
    out = [
        ("Stands and sways", W([(0.5, 2.2, 1, 40)], sway=0.09), {}),
        ("Slow stroll", W(pacing(0.5, 2, 6)), {}),
        ("Paces back and forth", W(pacing(1.1, 1.5, 10)), {}),
        ("Walks fast", W(pacing(1.9, 1, 12)), {}),
        ("Stops dead", W([(x, 2.2, 1.5, 3) for x in (1.8, 0.4, 3.2, -0.5, 1.5, 3.4, 0.2)]), {}),
        ("Turns back at once", W([(x, 2.4, 1.3, 0.1) for x in (2, 0.8, 2.6, 0, 1.8, -0.6, 3, 1.2, 2.4, 0.3)]), {}),
        ("Up and down stage", W([(0.8, 5.2, 1.0, 3), (1.2, 1.0, 1.0, 3), (0.5, 4.8, 1.2, 3), (1.0, 1.2, 1.2, 4)]), {}),
        ("Behind a tall lectern", W([(-1.6, 2.2, 1.0, 8), (1.5, 2.2, 1.0, 4), (-1.6, 2.2, 1.0, 7), (0.5, 3.0, 1.0, 5)]), {"tall": True}),
        ("Someone crosses behind", W(talk), {"others": [W([(4.4, 5.2, 1.1, 0)], start=(-4.4, 5.0), begin=j(9)), W([(-4.4, 5.0, 1.2, 0)], start=(4.4, 5.2), begin=j(24))]}),
        ("Someone crosses in front", W(talk), {"others": [W([(3.8, 0.6, 1.2, 0)], start=(-4.0, 0.7), begin=j(7)), W([(-4.0, 0.7, 1.1, 0)], start=(3.8, 0.6), begin=j(23))]}),
        ("Shakes hands", W([(1.0, 2.2, 1, 22), (3.0, 2.6, 1, 6)]), {"others": [W([(1.75, 2.3, 1.1, 5), (4.4, 4.0, 1.1, 0)], start=(4.4, 3.6), begin=8)]}),
        ("Dark suit, far corner", W([(3.6, 4.6, 0.9, 6), (1.5, 3.0, 0.9, 4), (4.0, 3.4, 1.0, 6), (2.0, 5.0, 0.9, 5)]), {"drop": 0.6}),
        ("Lidar at shin height", W(talk), {"shin": True}),
        ("Shin height, black pants", W(talk), {"shin": True, "drop": 0.55}),
        ("A stool gets left on stage", W(talk), {"others": [W([(2.2, 3.6, 1.2, 1.5), (4.4, 4.4, 1.2, 0)], start=(4.4, 4.0), begin=6)], "stool": (2.3, 3.7, 13.0)}),
        ("Network hiccups", W(talk), {"late": 0.05, "gaps": [(11, 0.8), (22, 1.2)]}),
        ("Sluggish camera", W(pacing(1.1, 1.5, 10)), {"lag": 0.22, "wrong": 0.25}),
        ("Sloppy line-up", W(talk), {"sloppy": 0.12}),
        ("Runs on, then talks", W([(0.5, 2.0, 2.6, 8), (2.4, 2.4, 1.0, 6), (0.0, 2.0, 1.0, 5)], start=(-4.7, 4.0), begin=3), {}),
        ("Out of sight while walking", W([(3.0, 2.4, 1.2, 4), (-0.6, 2.6, 1.3, 4), (2.8, 2.0, 1.4, 4), (0.0, 2.2, 1.2, 4)]), {"hide": ((3.2, 1.2), (9.6, 1.8), (17.0, 1.5))}),
        ("A whole talk", W(talk + [(-1.6, 2.2, 1.0, 9)] + pacing(1.2, 2, 6) + talk),
         {"others": [W([(4.4, 5.2, 1.1, 0)], start=(-4.4, 5.0), begin=j(20)), W([(3.8, 0.7, 1.2, 0)], start=(-4.0, 0.7), begin=j(50))], "drop": 0.3, "late": 0.02}),
    ]
    return [(name, walk, {"seed": int(r.integers(1e6)), **more}) for name, walk, more in out]


class Show:
    """One show, step by step: the lidar turns, the app thinks, the camera moves."""

    def __init__(self, walk, seed=0, others=(), drop=0.03, shin=False, stool=None, late=0.004, gaps=(),
                 lag=0.09, wrong=0.06, sloppy=0.03, tall=False, box=None, sense=True, hands=True,
                 height=HEIGHT, tall_person=1.75, hide=()):
        self.rng = np.random.default_rng(seed)
        self.walk, self.others, self.drop, self.shin, self.stool = walk, others, drop, shin, stool
        self.late, self.gaps, self.lag = late, gaps, lag
        self.solid = WALLS + (LECTERN if shin or tall else [])     # chest high, the lidar sees over it
        self.s = object.__new__(rig.Rig)
        self.s.tracker, self.s.operator = tracker.Tracker(), aim.Operator()
        self.s.trim = [0.0, 0.0]
        self.s.stage = self.s                        # all that it needs of one is the tracker
        t = self.s.tracker
        t.zone = [(x - LIDAR[0], y - LIDAR[1]) for x, y in ZONE]
        t.background = tracker.Background.learn([self.turn(-99 + k / 10, False) for k in range(50)])
        # box is an unknown camera: how fast compared to a typical one, how its curve bends, which way
        # it turns, and a moment when the zoom changes its speeds.
        self.box, self.sense, self.hands = box, sense, hands
        self.height, self.tall_person, self.hide = height, tall_person, hide
        # Otherwise the speeds were measured, but not perfectly.
        real = [camera.PracticeCamera.speed(k) for k in camera.STEPS]
        off = self.rng.normal(1, wrong / 2, (2, len(real)))
        self.speeds = camera.Speeds(list(camera.STEPS), *(np.multiply(real, off)).tolist(), True) \
            if box is None else camera.Speeds()
        spots = [(-3.6, 1.0), (3.6, 1.0), (3.4, 5.2), (-3.2, 5.2), (0.3, 2.6)]
        self.spots = [(x - LIDAR[0] + self.rng.normal(0, sloppy), y - LIDAR[1] + self.rng.normal(0, sloppy),
                                 *self.angles((x, y))) for x, y in spots]
        self.s.aim = aim.solve(self.spots).fit(self.spots)

    @staticmethod
    def angles(p):
        dx, dy = p[0] - CAMERA[0], p[1] - CAMERA[1]
        return math.degrees(math.atan2(dx, dy)) + 11, 3 - math.degrees(math.atan2(CAMERA[2], math.hypot(dx, dy)))

    def turns(self, step, t):
        """How fast the camera really turns at a step."""
        v = camera.PracticeCamera.speed(step)
        if self.box and v:
            fast, bend, way, zoom = self.box
            v = math.copysign(fast * 6 * (abs(v) / 6) ** bend, v) * way * (0.45 if zoom and t > zoom else 1)
        return v

    def arms(self, a, side, ahead, walk, t):
        """Someone who talks with both hands: they rest, talk, point and spread, one after another.

        Only what crosses the height that the lidar looks at counts."""
        out = []
        for s in (1, -1):
            def pose(n):
                """Height and direction of the upper arm and the forearm, and how busy they are."""
                r = np.random.default_rng([abs(int(walk.phase[0] * 1e6)), n, s + 1])
                kind = r.choice(["rest", "talk", "talk", "talk", "side", "front", "point", "high"])
                if kind == "rest":
                    return np.array([-1.45, 0.3, -1.4, 0.2, 0.0])
                if kind == "talk":                   # elbows down, hands in front between waist and chest
                    return np.array([r.uniform(-1.4, -1.0), r.uniform(0, 0.8), r.uniform(-0.3, 0.6), r.uniform(-0.5, 0.7), 1.0])
                if kind == "high":
                    return np.array([-0.6, 0.6, 1.1, 0.4, 0.5])
                up, way = r.uniform(-0.5, 0.1), {"side": 1.5, "front": 0.1}.get(kind, r.uniform(-0.3, 1.6))
                return np.array([up, way, up + 0.1, way, 0.3])
            long, now = 2.2, t + 50 + 0.7 * s        # something else every few seconds, within half a second
            k = min(1.0, (now % long) / 0.45)
            u, uw, f, fw, busy = pose(int(now // long) - 1) * (1 - k) + pose(int(now // long)) * k
            f += busy * 0.25 * math.sin(9 * t + s)
            fw += busy * 0.35 * math.sin(7 * t + 2 * s)
            at, z = a + side * 0.20 * s, 0.815 * self.tall_person
            for up, way, long_, r in ((u, uw, 0.30, 0.05), (f, fw, 0.42, 0.04)):
                to = (ahead * math.cos(way) + side * s * math.sin(way)) * math.cos(up)
                for d in np.arange(0, long_ + 0.01, 0.03):
                    if abs(z + d * math.sin(up) - self.height) < r:
                        out.append((at + to * d, r))
                at, z = at + to * long_, z + long_ * math.sin(up)
        return out

    def body(self, walk, t):
        a, b = walk.at(t), walk.at(t + 0.05)
        if a is None or walk is self.walk and any(g <= t < g + size for g, size in self.hide):
            return []
        v = (b - a) / 0.05 if b is not None else np.zeros(2)
        speed = np.hypot(*v)
        ahead = v / speed if speed > 0.1 else np.array([0.0, -1.0])
        side = np.array([-ahead[1], ahead[0]])
        swing = min(speed, 1.6) * 0.2 * math.sin(2 * math.pi * (0.6 + 0.3 * speed) * t)
        if self.shin:
            return [(a + side * 0.10 * s + ahead * swing * s, 0.06) for s in (1, -1)]
        # People talk with their hands: now and then an arm reaches well out.
        wave = max(0.0, math.sin(0.7 * t + walk.phase[0]) - 0.4) * 0.8
        arms = [(a + side * (0.27 + 0.5 * wave * (s > 0)) * s + ahead * swing * 0.8 * s, 0.045) for s in (1, -1)]
        if self.hands and walk is self.walk:
            if speed <= 0.3:                             # turns a little while talking
                turn = 1.4 * math.sin(0.55 * t + walk.phase[1])
                ahead = np.array([math.sin(turn), -math.cos(turn)])
                side = np.array([-ahead[1], ahead[0]])
            arms = self.arms(a, side, ahead, walk, t)
        return [(a + side * 0.09, 0.13), (a - side * 0.09, 0.13), *arms]

    def turn(self, t, people=True):
        a = np.arange(0, 360, 0.72) + self.rng.uniform(0, 0.72)
        w = np.column_stack((np.sin(np.radians(a)), np.cos(np.radians(a))))
        far, soft = np.full(len(a), np.inf), np.zeros(len(a))
        for (x1, y1), (x2, y2) in self.solid:
            x1, x2, y1, y2 = x1 - LIDAR[0], x2 - LIDAR[0], y1 - LIDAR[1], y2 - LIDAR[1]
            with np.errstate(divide="ignore", invalid="ignore"):
                det = w[:, 0] * (y2 - y1) - w[:, 1] * (x2 - x1)
                r, k = (x1 * (y2 - y1) - y1 * (x2 - x1)) / det, (x1 * w[:, 1] - y1 * w[:, 0]) / det
            far = np.where((r > 0) & (k >= 0) & (k <= 1) & (r < far), r, far)
        round_ = []
        if people:
            round_ += [(c, r, self.drop) for c, r in self.body(self.walk, t)]
            for o in self.others:
                round_ += [(c, r, 0.05) for c, r in self.body(o, t)]
        if self.stool and t > self.stool[2]:
            round_.append((np.array(self.stool[:2]), 0.16, 0.05))
        for c, r, drop in round_:
            c = c - LIDAR
            along = w @ c
            off = c @ c - along ** 2
            d = along - np.sqrt(np.maximum(r * r - off, 0))
            hit = (along > 0) & (off < r * r) & (d < far)
            far, soft = np.where(hit, d, far), np.where(hit, drop, soft)
        far = far + self.rng.normal(0, 0.008 + 0.0015 * np.minimum(far, 12), len(far))
        ok = np.isfinite(far) & (far < 11.5) & (self.rng.random(len(far)) > np.maximum(soft, 0.02))
        return list(zip((a[ok] % 360).tolist(), (far[ok] * 1000).tolist()))

    look = 0.1               # seconds between two looks at the camera. That's what a real one allows
    fresh = 0.012            # seconds since the beam passed them when a turn ends

    def run(self):
        s, dt = self.s, 0.005
        t, end = max(0.0, self.walk.begin - 2), self.walk.end
        first = self.walk.at(self.walk.begin + 0.01)
        at, rate, want = np.array(self.angles(first)), np.zeros(2), np.zeros(2)
        steer, turns, next_turn, next_look, last, sent = aim.Steer(self.speeds), [], t, t, t, (0, 0)
        rows, lost, wrong, going = [], 0, 0, [(0, (0, 0))]
        while t < end:
            if t >= next_turn:
                next_turn += 0.1
                delay = self.late * self.rng.uniform(0.5, 1.5)
                for g, size in self.gaps:
                    if g <= t < g + size:
                        delay = 99                     # these never arrive
                turns.append((t + delay, t - self.fresh, self.turn(t - self.fresh)))
            while turns and turns[0][0] <= t:
                _, when, points = turns.pop(0)
                if turns and turns[0][0] > 90:
                    continue
                s.tracker.add(points, when + (self.late if self.late < 0.03 else 0))
            turns = [q for q in turns if q[0] < t + 50]
            if t >= next_look:
                next_look = t + self.look
                seen = np.round(at * camera.UNITS) / camera.UNITS
                if self.sense:
                    self.speeds.saw(t, tuple(seen))
                steps = s._steps(steer, tuple(seen), t, min(t - last, 0.25))
                last = t
                if steps != sent:
                    going.append((t + 0.02, steps))    # on its way over the network
                    sent = steps
                    self.speeds.told(t, steps)
            while len(going) > 1 and going[1][0] <= t:
                going.pop(0)
            want = np.array([self.turns(k, t) for k in going[0][1]])
            rate = rate + (want - rate) * dt / self.lag
            at = at + rate * dt
            t += dt
            p = self.walk.at(t)
            if p is None:
                continue
            real, far = self.angles(p), math.hypot(p[0] - CAMERA[0], p[1] - CAMERA[1])
            off = math.radians(at[0] - real[0]) * far
            who = s.tracker.followed
            if who is None:
                lost += 1
            elif np.hypot(*(who.spot + LIDAR - p)) > 0.9:
                wrong += 1
            rows.append((t, off, rate[0], rate[1], math.radians(at[1] - real[1]) * far))
        a = np.array(rows)
        self.rows = a
        return {**self.score(a, lost / len(a), wrong / len(a)), "past": self.past(a)}

    def past(self, a):
        """How far the shot slides past the speaker when they stop, in feet, on average."""
        t, off = a[:, 0], a[:, 1]
        x = np.array([(self.walk.at(v) if self.walk.at(v) is not None else (np.nan, 0))[0] for v in t[::20]])
        v = np.convolve(np.diff(x) / 0.1, np.ones(3) / 3, "same")
        out = []
        for k in range(8, len(v) - 12):
            if abs(v[k]) < 0.15 and abs(v[k - 4]) > 0.5 and np.abs(v[k:k + 8]).max() < 0.25:
                way = np.sign(v[k - 4])
                out.append(max(0.0, float((off[k * 20:k * 20 + 300] * way).max())))
        return float(np.mean(out) / FT) if out else 0.0

    @staticmethod
    def score(a, lost, wrong):
        off, pan = np.abs(a[:, 1]), a[:, 2]
        slow = np.convolve(pan, np.ones(20) / 20, "valid")[::20]          # a tenth of a second each
        push = np.diff(slow) / 0.1
        # A change of direction that the eye would notice.
        way = np.sign(np.where(np.abs(slow) < 0.25, 0, slow))
        way = way[way != 0]
        minutes = len(a) * 0.005 / 60
        return {"middle": float((off < FRAME / 6).mean()), "out": float((off > FRAME / 2).mean()),
                "worst": float(off.max() / FT), "typical": float(np.median(off) / FT),
                "jerk": float(np.sqrt((np.diff(push) ** 2).mean()) / 0.1),
                "turns": float((np.diff(way) != 0).sum() / minutes),
                "still": float((np.abs(slow) < 0.05).mean()), "lost": lost, "wrong": wrong}


def cost(r):
    """One number for how good a show looked. Lower is better."""
    return (3 * (1 - r["middle"]) + 12 * r["out"] + 0.15 * r["typical"] + 0.03 * r["jerk"]
            + 0.05 * r["turns"] + 6 * r["wrong"])


def play(job):
    seed, k = job
    name, walk, more = shows(seed)[k]
    return name, Show(walk, **more).run()


def main():
    print(f"{'':28}middle  out  typical  worst  jerk  turns  wrong  cost")
    total = []
    for k in range(21):
        name, r = play((int(sys.argv[1]) if len(sys.argv) > 1 else 0, k))
        total.append(cost(r))
        print(f"{name:28}{r['middle']:5.0%} {r['out']:5.0%} {r['typical']:5.1f} ft {r['worst']:4.1f} ft "
              f"{r['jerk']:5.1f} {r['turns']:5.1f} {r['wrong']:5.0%} {total[-1]:6.2f}")
    print(f"{'Average':28}{'':44}{np.mean(total):6.2f}")


if __name__ == "__main__":
    main()
