"""Turns a walk along the edge of the stage into its outline."""
import math

import numpy as np

import tracker

INSIDE = 0.30            # metres: people walk about this far in from the real edge
CELL = 0.06


def area(c):
    x, y = np.asarray(c, float).T
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def thin(points, step=0.15):
    """Only the points where they had moved on a bit."""
    out = [np.asarray(points[0], float)]
    for p in points[1:]:
        if np.hypot(*(np.asarray(p) - out[-1])) >= step:
            out.append(np.asarray(p, float))
    return np.array(out)


def lap(path):
    """The part of the walk that goes once around: (its points, whether it met itself again).

    Coming from the wings and leaving again don't belong to it."""
    n = len(path)
    if n < 12:
        return path, False
    x, y = path.T
    turn = np.concatenate(([0.0], np.cumsum(x[:-1] * y[1:] - x[1:] * y[:-1])))
    i, j = np.triu_indices(n, 10)
    size = np.abs(turn[j] - turn[i] + x[j] * y[i] - x[i] * y[j]) / 2
    gap = np.hypot(x[i] - x[j], y[i] - y[j])
    if not (gap < 0.7).any():
        return path, False
    # The biggest loop, but not a second round: that one encloses the same ground twice.
    size = np.where(gap < 0.7, size, 0)
    box = float(np.ptp(x) * np.ptp(y))
    size = np.where(size > box, 0, size)
    k = int(size.argmax())
    # Of loops that are about as big, the one that meets itself best.
    good = np.flatnonzero(size > 0.97 * size[k])
    k = good[gap[good].argmin()]
    return path[i[k]:j[k] + 1], bool(size[k] > 0.4 * box)


def simplify(c, off):
    """Leave out corners that hardly matter (Douglas and Peucker)."""
    def cut(p):
        if len(p) < 3:
            return p
        d = p[-1] - p[0]
        away = np.abs(d[0] * (p[:, 1] - p[0, 1]) - d[1] * (p[:, 0] - p[0, 0])) / max(np.hypot(*d), 1e-9)
        k = int(away.argmax())
        return p[[0, -1]] if away[k] < off else np.concatenate((cut(p[:k + 1])[:-1], cut(p[k:])))
    k = int(np.hypot(*(c - c[0]).T).argmax())
    return np.concatenate((cut(c[:k + 1])[:-1], cut(np.concatenate((c[k:], c[:1])))[:-1]))


def border(full, x0, y0):
    """The outer border of the biggest patch in a grid."""
    full = np.pad(full, 1)
    on = {}
    for r, c in np.argwhere(full):                   # edges with the patch on their left
        for near, a, b in (((r - 1, c), (c, r), (c + 1, r)), ((r, c + 1), (c + 1, r), (c + 1, r + 1)),
                           ((r + 1, c), (c + 1, r + 1), (c, r + 1)), ((r, c - 1), (c, r + 1), (c, r))):
            if not full[near]:
                on.setdefault(a, []).append(b)
    best = None
    while on:
        start = at = next(iter(on))
        loop = []
        while at in on:
            loop.append(at)
            after = on[at].pop()
            if not on[at]:
                del on[at]
            at = after
            if at == start:
                break
        if len(loop) > 3 and (best is None or area(loop) > area(best)):
            best = loop
    return np.array(best, float) * CELL + (x0 - CELL, y0 - CELL)


def shape(points):
    """The corners of the stage from where somebody walked, or None if that isn't a way around."""
    if len(points) < 12:
        return None
    path, _ = lap(thin(points))
    if len(path) < 12 or abs(area(path)) < 2:
        return None
    ring = np.concatenate((path, path[:1]))
    dense = np.concatenate([a + (b - a) * np.linspace(0, 1, max(2, math.ceil(np.hypot(*(b - a)) / 0.08)))[:, None]
                            for a, b in zip(ring[:-1], ring[1:])])
    low, high = path.min(axis=0) - INSIDE - 0.2, path.max(axis=0) + INSIDE + 0.2
    if (high - low).max() > 45:
        return None
    gx, gy = np.meshgrid(np.arange(low[0], high[0], CELL), np.arange(low[1], high[1], CELL))
    grid = np.column_stack((gx.ravel(), gy.ravel())) + CELL / 2
    full = tracker.inside(grid, path).reshape(gx.shape)
    reach = math.ceil(INSIDE / CELL)                 # and a bit more all around
    dy, dx = np.mgrid[-reach:reach + 1, -reach:reach + 1]
    disk = np.argwhere(np.hypot(dx, dy) * CELL <= INSIDE) - reach
    for x, y in {(int(a), int(b)) for a, b in (dense - low) / CELL}:
        full[np.clip(y + disk[:, 0], 0, full.shape[0] - 1), np.clip(x + disk[:, 1], 0, full.shape[1] - 1)] = True
    c, off = border(full, *low), 0.10
    out = simplify(c, off)
    while len(out) > 24:
        off *= 1.25
        out = simplify(c, off)
    return [[round(float(x), 3), round(float(y), 3)] for x, y in out]
