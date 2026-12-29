"""Loads the planners in algorithms/ and turns way points into a route the drone can follow."""
import glob
import importlib.util
import os
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.ndimage import gaussian_filter1d

from space import NoRoute, Space, wl

HERE = os.path.dirname(os.path.abspath(__file__))
RADIUS = 0.38  # x500, centre to propeller tip
DS = 0.05  # m between the points of a track
_loaded = {}


def algorithms():
    """All planners, reloading files that changed. A broken file is listed with its error."""
    out = []
    for f in sorted(glob.glob(f'{HERE}/algorithms/*.py')):
        key = os.path.basename(f)[:-3]
        if key.startswith('_'):
            continue
        stamp = os.path.getmtime(f)
        if key not in _loaded or _loaded[key][0] != stamp:
            try:
                spec = importlib.util.spec_from_file_location(f'algorithms_{key}', f)
                mod = importlib.util.module_from_spec(spec)
                sys.modules[spec.name] = mod
                spec.loader.exec_module(mod)
                mod.plan  # must exist
                _loaded[key] = stamp, mod, None
            except Exception as e:
                _loaded[key] = stamp, None, f'{type(e).__name__}: {e}'
        _, mod, err = _loaded[key]
        out.append({'key': key, 'name': getattr(mod, 'NAME', key), 'about': getattr(mod, 'ABOUT', ''), 'params': getattr(mod, 'PARAMS', []),
                    'avoids': getattr(mod, 'AVOIDS', True), 'error': err, 'order': getattr(mod, 'ORDER', 5), 'builtin': hasattr(mod, 'ORDER')})
    return sorted(out, key=lambda a: (a['order'], a['name']))


def plan(space, algo, points, params):
    """Route through all points. Returns the route and notes for the user; raises NoRoute."""
    known = {a['key']: a for a in algorithms()}
    if algo not in known:
        raise NoRoute(f'There is no planner called "{algo}".')
    if known[algo]['error']:
        raise NoRoute(f"{algo}.py has an error: {known[algo]['error']}")
    mod, margin = _loaded[algo][1], float(params.get('margin', .85))
    p = {q['key']: float(params.get(q['key'], q['default'])) for q in getattr(mod, 'PARAMS', [])}
    p['margin'] = margin
    pts, notes = [np.asarray(q, float) for q in points], []
    if len(pts) < 2:
        raise NoRoute('Set at least one point to fly to.')
    if known[algo]['avoids']:
        for i, q in enumerate(pts):
            name = 'The drone' if i == 0 else f'Point {i}'
            if not space.inside(q):
                raise NoRoute(f'{name} is outside the world.')
            r = space.free_near(q, margin, 2.5)
            if r is None:
                raise NoRoute(f'{name} is too close to an obstacle: {max(space.distance(q), 0):.2f} m of room, {margin:.2f} m needed. Move it or reduce the safety distance.')
            moved = float(np.linalg.norm(r - q))
            if moved > .05 and i:
                notes.append(f'Moved point {i} by {moved:.1f} m, it was too close to an obstacle.')
            pts[i] = r
    out = [np.asarray(points[0], float)]
    if np.linalg.norm(pts[0] - out[0]) > .05:
        out.append(pts[0])
    for i, (a, b) in enumerate(zip(pts, pts[1:])):
        if np.linalg.norm(b - a) < .05:
            continue
        leg = mod.plan(space, a.copy(), b.copy(), dict(p))
        if leg is None or len(leg) < 2:
            raise NoRoute(f"No route from {'the drone' if i == 0 else f'point {i}'} to point {i + 1} that stays {margin:.2f} m away from obstacles. "
                          'Reduce the safety distance, move the point or try another planner.')
        leg = [np.asarray(q, float) for q in leg]
        if not all(q.shape == (3,) and np.isfinite(q).all() for q in leg):
            raise NoRoute(f'{algo}.py returned points that are not valid.')
        out += leg[1:]
    if len(out) < 2:
        raise NoRoute('The points are where the drone is already.')
    return out, notes


class Track:
    """A route rounded off, with the highest speed for every place. Speed can change while flying."""

    def __init__(self, route, space=None, acc=1.0, slow=True):
        pts = wl.resample(route, DS)
        step = np.linalg.norm(np.diff(pts, axis=0), axis=1)
        pts = np.vstack([pts[:1], pts[1:][step > 1e-6]])
        raw = float(space.distance(pts).min()) if space else 0
        for sigma in (.7, .45, .25, .12):  # as round as the obstacles allow
            n = min(int(4 * sigma / DS), len(pts) - 1)
            ext = np.vstack([2 * pts[0] - pts[n:0:-1], pts, 2 * pts[-1] - pts[-2:-n - 2:-1]])  # keeps both ends in place
            q = gaussian_filter1d(ext, sigma / DS, axis=0)[n:n + len(pts)]
            if space is None or space.distance(q).min() >= raw - .06:
                break
        s = np.append(0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1)))
        self.n = max(int(s[-1] / DS), 2)
        at = np.linspace(0, s[-1], self.n + 1)
        self.p = np.stack([np.interp(at, s, q[:, k]) for k in range(3)], 1)
        self.ds, self.length, self.acc = s[-1] / self.n, float(s[-1]), acc
        t = np.gradient(self.p, self.ds, axis=0)
        self.t = t / np.maximum(np.linalg.norm(t, axis=1), 1e-9)[:, None]
        self.k = gaussian_filter1d(np.gradient(self.t, self.ds, axis=0), 2, axis=0, mode='nearest')
        lim = np.sqrt(.8 * acc / np.maximum(np.linalg.norm(self.k, axis=1), 1e-4))
        self.clear = space.distance(self.p) if space else np.full(self.n + 1, 9.0)
        if slow and space:
            lim = np.minimum(lim, np.where(self.clear >= 2.4, 99, np.maximum(2.5 * (self.clear - .2), .4)))
        lim = np.minimum(lim, np.where(self.t[:, 2] > 0, 2.5, 1.3) / np.maximum(abs(self.t[:, 2]), 1e-3))  # climb and sink rate
        lim[-1] = 0
        for i in range(self.n - 1, -1, -1):  # brake in time
            lim[i] = min(lim[i], np.sqrt(lim[i + 1] ** 2 + 2 * acc * self.ds))
        self.lim, self.s, self.v = np.maximum(lim, .25), 0.0, 0.0

    def seconds(self, speed):
        v = np.minimum(self.lim, speed)
        for i in range(1, len(v)):
            v[i] = min(v[i], np.sqrt((v[i - 1] if i > 1 else .25) ** 2 + 2 * self.acc * self.ds))
        return float((self.ds / np.maximum(v, .25)).sum())

    def step(self, dt, speed, keep_up=1.0):
        """Move on by dt; keep_up < 1 when the drone falls behind. Returns position, velocity, acceleration."""
        i = min(int(self.s / self.ds), self.n)
        want, old = (min(speed, self.lim[i]) if speed > 0 else 0.0), self.v
        self.v = float(np.clip(want, old - 1.6 * self.acc * dt, old + self.acc * dt))
        self.s = min(self.s + self.v * dt * keep_up, self.length)
        x = self.s / self.ds
        i = min(int(x), self.n - 1)
        w = x - i
        t = self.t[i]
        return (1 - w) * self.p[i] + w * self.p[i + 1], t * self.v * keep_up, t * (self.v - old) / dt * keep_up + self.k[i] * self.v ** 2

    @property
    def done(self):
        return self.s >= self.length - 1e-6


def describe(route, space, speed, acc, slow, radius=RADIUS):
    """What the app shows about a route."""
    tr = Track(route, space, acc, slow)
    away = np.linalg.norm(tr.p - tr.p[0], axis=1) > 1.0  # the drone starts close to the ground
    c = np.where(away, tr.clear, 9)
    k = int(c.argmin())
    every = max(1, tr.n // 1500)
    return tr, {'path': tr.p[::every].round(3).tolist() + [tr.p[-1].round(3).tolist()], 'length': round(tr.length, 1), 'seconds': round(tr.seconds(speed), 1),
                'clearance': round(float(min(c[k], 5)), 2), 'closest': tr.p[k].round(2).tolist(), 'hits': bool(c[k] < radius)}


def compare(space, points, params, speed, acc, slow, radius=RADIUS):
    """Every planner on the same task, three at a time."""
    def one(a):
        t = time.perf_counter()
        try:
            r, _ = plan(space, a['key'], points, params.get(a['key'], params.get('*', {})))
            ms = (time.perf_counter() - t) * 1000
            return {'key': a['key'], 'name': a['name'], 'ms': round(ms), **describe(r, space, speed, acc, slow, radius)[1]}
        except Exception as e:
            return {'key': a['key'], 'name': a['name'], 'error': str(e)}
    with ThreadPoolExecutor(3) as pool:
        return list(pool.map(one, algorithms()))
