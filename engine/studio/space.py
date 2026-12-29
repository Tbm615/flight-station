"""The free space of a world, as the path planners see it.

A planner gets a Space and works in Gazebo coordinates (x east, y north, z up, metres):
  space.distance(points)        distance to the nearest obstacle, for one or many points
  space.line_free(a, b, margin) True when the straight line keeps that distance
  space.shorten(path, margin)   cut unnecessary corners
  space.find(name, a, b, p)     a route from one of the built-in planners (flightcore, written in Rust)
  space.d, space.lo, space.res  the raw distance grid: d[i, j, k] is at lo + res * (i, j, k)
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import flightcore  # noqa: E402
import worldlib as wl  # noqa: E402


class NoRoute(Exception):
    """Raised by a planner when there is no way, with a sentence for the user."""


class Space:
    def __init__(self, d, lo, res, info=None):
        self.d, self.lo, self.res, self.info = np.ascontiguousarray(d, dtype=np.float32), np.asarray(lo, float), float(res), info
        self.hi = self.lo + self.res * (np.array(self.d.shape) - 1)
        self.grid = flightcore.Grid(self.d, self.res)

    @classmethod
    def of(cls, info):
        g = wl.grid(info)
        return cls(g.d, g.lo, g.res, info)

    def cell(self, p):
        return (np.asarray(p, float) - self.lo) / self.res

    def distance(self, pts):
        p = np.asarray(pts, float)
        out = np.frombuffer(self.grid.sample(np.atleast_2d(self.cell(p)).astype('<f8').tobytes()), '<f4')
        return float(out[0]) if p.ndim == 1 else out

    def exact(self, pts):
        """Slower and more exact than the grid where the world file allows it; used to score flights."""
        return wl.distances(self.info, pts) if self.info else self.distance(np.atleast_2d(pts))

    def push(self, p, h=0.4):
        """Unit vector that points away from the nearest obstacle."""
        p = np.asarray(p, float)
        q = np.array([p + s * h * np.eye(3)[a] for a in range(3) for s in (1, -1)])
        d = self.distance(q)
        g = np.array([d[0] - d[1], d[2] - d[3], d[4] - d[5]], float)
        return g / max(np.linalg.norm(g), 1e-6)

    def line_free(self, a, b, margin):
        return self.grid.free(self.cell(a).tolist(), self.cell(b).tolist(), margin)

    def inside(self, p):
        p = np.asarray(p, float)
        return bool((p >= self.lo).all() and (p <= self.hi).all())

    def ground(self, p, down=60.0):
        """Height of the first surface below p."""
        c = np.round(self.cell(p)).astype(int)
        floor = float(min(self.lo[2], (self.info or {}).get('start', [0, 0, self.lo[2]])[2]))  # the grid can begin above the ground
        if (c[:2] < 0).any() or (c[:2] >= self.d.shape[:2]).any():
            return floor
        col = self.d[c[0], c[1], :max(min(c[2], self.d.shape[2] - 1), 0) + 1]
        hit = np.flatnonzero(col < self.res * .5)
        if not len(hit):
            return floor
        k = hit[-1]
        z = float(self.lo[2] + self.res * k)
        return max(z, z + self.res - float(col[k + 1])) if k + 1 < len(col) else z  # the next cell knows how far below it the surface is

    def free_near(self, p, margin, reach=2.0):
        """The nearest point with enough room, or None."""
        p = np.asarray(p, float)
        if self.inside(p) and self.distance(p) >= margin and self.d[tuple(np.round(self.cell(p)).astype(int))] >= margin:
            return p
        r = int(math.ceil(reach / self.res))
        c = np.round(self.cell(p)).astype(int)
        a, b = np.maximum(c - r, 0), np.minimum(c + r + 1, self.d.shape)
        if (b <= a).any():
            return None
        ok = np.argwhere(self.d[a[0]:b[0], a[1]:b[1], a[2]:b[2]] >= margin)
        if not len(ok):
            return None
        q = (ok + a) * self.res + self.lo
        far = np.linalg.norm(q - p, axis=1)
        k = int(far.argmin())
        return q[k] if far[k] <= reach else None

    def shorten(self, path, margin):
        if len(path) < 2:
            return path
        return [np.array(q) * self.res + self.lo for q in self.grid.shorten([self.cell(q).tolist() for q in path], margin)]

    def find(self, name, start, goal, p):
        """name: a_star, theta_star, dijkstra ...; see the files in algorithms/ for their settings. None when there is no way."""
        out = self.grid.find(name, self.cell(start).tolist(), self.cell(goal).tolist(), float(p['margin']), {k: float(v) for k, v in p.items()})
        return out and [np.array(q) * self.res + self.lo for q in out]
