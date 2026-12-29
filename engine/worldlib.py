"""Shared geometry for the PX4 test worlds: exact obstacle distances and a 3D A* planner.

Coordinates are Gazebo world coordinates (ENU: x east, y north, z up), in metres.
An obstacle is a dict: t = box | cyl | sph, p = centre, r = roll/pitch/yaw,
s = box size [x, y, z] | cylinder [radius, length] | sphere [radius],
mv = 1 when it is the volume swept by a moving obstacle.
"""
import heapq
import json
import math
import os

import numpy as np


def rot(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y))
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def distance(ob, pts):
    """Signed distance from each point to one obstacle (negative inside)."""
    d = np.asarray(pts, float) - np.asarray(ob['p'], float)
    if ob['t'] == 'sph':
        return np.linalg.norm(d, axis=-1) - ob['s'][0]
    if any(ob['r']):
        d = d @ rot(ob['r'])
    if ob['t'] == 'box':
        q = np.abs(d) - np.asarray(ob['s'], float) / 2
    else:
        q = np.stack([np.hypot(d[..., 0], d[..., 1]) - ob['s'][0], np.abs(d[..., 2]) - ob['s'][1] / 2], -1)
    return np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(-1), 0)


def clearance(obstacles, pts):
    """Distance from each point to the nearest obstacle."""
    pts = np.atleast_2d(np.asarray(pts, float))
    out = np.full(len(pts), np.inf)
    for ob in obstacles:
        out = np.minimum(out, distance(ob, pts))
    return out


def radius(ob):
    s = ob['s']
    return {'box': lambda: math.sqrt(sum(v * v for v in s)) / 2,
            'cyl': lambda: math.hypot(s[0], s[1] / 2), 'sph': lambda: s[0]}[ob['t']]()


class Grid:
    """Truncated distance field on a regular grid, used for planning."""

    def __init__(self, obstacles, lo, hi, res, trunc=2.5):
        self.lo, self.res = np.asarray(lo, float), res
        self.n = np.maximum(np.round((np.asarray(hi, float) - self.lo) / res).astype(int) + 1, 1)
        self.d = np.full(self.n, trunc)
        for ob in obstacles:
            c, reach = np.asarray(ob['p'], float), radius(ob) + trunc
            a = np.clip(np.floor((c - reach - self.lo) / res).astype(int), 0, self.n)
            b = np.clip(np.ceil((c + reach - self.lo) / res).astype(int) + 1, 0, self.n)
            if (b <= a).any():
                continue
            ax = [self.lo[k] + res * np.arange(a[k], b[k]) for k in range(3)]
            pts = np.stack(np.meshgrid(*ax, indexing='ij'), -1)
            view = self.d[a[0]:b[0], a[1]:b[1], a[2]:b[2]]
            np.minimum(view, distance(ob, pts), out=view)

    def idx(self, p):
        return tuple(np.clip(np.round((np.asarray(p, float) - self.lo) / self.res).astype(int), 0, self.n - 1))

    def pos(self, i):
        return self.lo + self.res * np.asarray(i, float)

    def line_free(self, a, b, margin):
        n = max(int(np.linalg.norm(b - a) / (self.res * 0.4)), 2)
        pts = a + (b - a) * np.linspace(0, 1, n)[:, None]
        i = np.clip(np.round((pts - self.lo) / self.res).astype(int), 0, self.n - 1)
        return bool((self.d[i[:, 0], i[:, 1], i[:, 2]] >= margin).all())

    def astar(self, start, goal, margin):
        s, g = self.idx(start), self.idx(goal)
        for name, c in (('start', s), ('goal', g)):
            if self.d[c] < margin:
                raise ValueError(f'{name} {self.pos(c).round(2)} has only {self.d[c]:.2f} m clearance')
        free, n = self.d >= margin, self.n
        moves = [(i, j, k, math.sqrt(i * i + j * j + k * k)) for i in (-1, 0, 1) for j in (-1, 0, 1)
                 for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)]
        cost, came, done = {s: 0.0}, {}, set()
        heap = [(math.dist(s, g), s)]
        while heap:
            _, c = heapq.heappop(heap)
            if c in done:
                continue
            if c == g:
                path = [c]
                while c in came:
                    c = came[c]
                    path.append(c)
                return [self.pos(i) for i in reversed(path)]
            done.add(c)
            for i, j, k, step in moves:
                m = (c[0] + i, c[1] + j, c[2] + k)
                if min(m) < 0 or m[0] >= n[0] or m[1] >= n[1] or m[2] >= n[2] or not free[m] or m in done:
                    continue
                w = cost[c] + step * (1.0 + 0.4 * max(0.0, 2.0 - self.d[m]))
                if w < cost.get(m, 1e18):
                    cost[m], came[m] = w, c
                    heapq.heappush(heap, (w + math.dist(m, g), m))
        raise ValueError('no route between start and goal')

    def plan(self, points, margin):
        """Shortest smooth-ish route that visits every point in order."""
        out = [np.asarray(points[0], float)]
        for a, b in zip(points, points[1:]):
            a, b = np.asarray(a, float), np.asarray(b, float)
            if self.line_free(a, b, margin):
                out.append(b)
                continue
            raw = [a] + self.astar(a, b, margin)[1:-1] + [b]
            i = 0
            while i < len(raw) - 1:
                j = len(raw) - 1
                while j > i + 1 and not self.line_free(raw[i], raw[j], margin):
                    j -= 1
                out.append(raw[j])
                i = j
        return out


def resample(route, step=0.1):
    pts = [np.asarray(route[0], float)]
    for a, b in zip(route, route[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(int(math.ceil(np.linalg.norm(b - a) / step)), 1)
        pts += [a + (b - a) * k / n for k in range(1, n + 1)]
    return np.array(pts)


class MeshGrid(Grid):
    """The same distance field, read from the file that map_worlds.py made from the real meshes."""

    def __init__(self, lo, res, d, near=None, route=None):
        self.lo, self.res, self.d, self.n = np.asarray(lo, float), float(res), d, np.array(d.shape)
        self.near, self.route = near, route

    @classmethod
    def read(cls, path, route):
        z = np.load(path)
        return cls(z['lo'], z['res'], z['d'].astype('float32') / 50, z['near'], resample(route, 0.3))

    def at(self, pts):
        from scipy.ndimage import map_coordinates
        return map_coordinates(self.d, ((np.atleast_2d(pts) - self.lo) / self.res).T, order=1, mode='nearest')

    def clearance(self, pts):
        """Exact to about 2 cm near the reference route, elsewhere as exact as the grid (0.4 m cells)."""
        from scipy.spatial import cKDTree
        pts = np.atleast_2d(np.asarray(pts, float))
        out = self.at(pts)
        close = cKDTree(self.route).query(pts)[0] < 1.0
        if len(self.near) and close.any():
            out[close] = np.minimum(cKDTree(self.near).query(pts[close])[0], 2.5)
        return out


def load(path):
    with open(path) as f:
        info = json.load(f)
    if info.get('grid'):
        info['mesh'] = MeshGrid.read(os.path.join(os.path.dirname(path), info['grid']), info['route'])
    return info


def distances(info, pts):
    """Distance from each point to the nearest thing the drone can hit, for any test world."""
    return info['mesh'].clearance(pts) if 'mesh' in info else clearance(info['obstacles'], pts)


def grid(info, res=0.4):
    return info['mesh'] if 'mesh' in info else Grid(info['obstacles'], *info['bounds'], res)
