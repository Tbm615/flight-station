#!/usr/bin/env python3
"""Build the reference data of the realistic (mesh) worlds.

For every world: a distance grid made from the real collision meshes (truth/NAME.npz), a start
pose on the ground, a goal and a collision-free reference route (truth/NAME.json).
"""
import json
import math
import os
import sys

import numpy as np
from scipy import ndimage
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree

import meshmap
import worldlib as wl

HERE = os.path.dirname(os.path.abspath(__file__))
RES = {'small_house': .2, 'warehouse_hall': .2, 'factory_hall': .25}  # grid cell, others 0.4 m
# Fixed way points (x, y, height above the lowest surface); the planner connects them.
VIA = {'lake_house': [(12, -15, 3), (15, 4, 3), (3, 22, 3.5), (-13, 8, 3), (0, -20.5, 1.6)],
       'solar_farm': [(1, 14.5, 2), (-12, 21, 2.5), (-28, 26, 2.5), (-45, 29, 2.5), (-70, 20, 2.5), (-30, 13, 2), (-14, -10, 2)],
       'river_pipeline': [(30, 12, 5), (0, 24, 5.5), (-35, 36, 3), (-44, 5, 3), (-22, -8, 2)],
       'factory_hall': [(-12, -5, 2), (-12, 5, 4.5), (0, 5, 5), (12.8, 4, 3), (12.8, -6, 1.7), (0, -6.3, 1.7), (-6, -5, 1.5)],
       'warehouse_hall': [(1.2, 5, 1.3), (1.2, 7.4, 1.3), (-.8, 7, 4.1), (-3.5, 8.6, 1.8), (-3.5, 3, 1.3), (-2, -4, 1.4), (1, -8, 1.2)],
       'small_house': [(-6, .3, 1.2), (-2.5, -1.5, 1.2), (-6, -3.3, 1.3), (-2.5, -1.5, 1.2), (0, 2.5, 1.2), (5.5, -1, 1.2), (4, -3.4, 1)]}
# about, start (x, y, z of the ground there, yaw), region (x0, x1, y0, y1), highest flight above
# ground, planner clearance, wanted route length, True = stay between a floor and a ceiling
WORLDS = {
    'lake_house': ('House by a lake: steep terrain, boulders, tall pines, porch and driveway.', (-10, -14, 6.4, 1.57), (-60, 55, -60, 45), 9, 1.1, 110, False),
    'factory_hall': ('Brick factory: roof beams, walkway, stairs, pillars, crates and barrels.', (0, 0, 0, 0), (-26, 26, -20, 20), 12, .8, 80, True),
    'warehouse_hall': ('Small storage hall: racks, stacked cartons, pallets, narrow aisles.', (0, 0, 0, 0), (-7, 7, -10, 10), 5, .7, 30, False),
    'small_house': ('Furnished flat: rooms, doorways, tables, lamps, gym gear.', (0, 0, 0, 0), (-10, 10, -6, 6), 2.2, .55, 25, False),
    'cave_darpa': ('Natural cave scanned in 3D (Jenolan), DARPA SubT cave circuit 08.', (0, 0, 0, 0), (-12, 130, -75, 75), 60, .95, 110, True),
    'subway_darpa': ('Underground station: halls, platforms, stairwells, DARPA SubT urban circuit 02.', (0, 0, 0, 0), (-90, 73, -90, 40), 40, .85, 100, True),
    'finals_darpa': ('DARPA SubT finals course: tunnels, urban halls and caves joined together.', (0, 0, 0, 0), (-12, 120, -70, 70), 40, .85, 110, True),
    'river_pipeline': ('River valley: pipeline, bridge, solar panels, steep banks and a rock tunnel.', (0, 0, 0, 0), (-58, 58, -60, 78), 7, 1.2, 110, False),
    'solar_farm': ('Hilly farm: barn, fences, long rows of solar panels.', (0, 0, 0, 3.14), (-80, 34, -95, 56), 6, 1.2, 110, False),
    'construction_site': ('Building site: brick shells, stud walls, lumber, sand piles.', (-9, 0, 0, 0), (-15, 29, -13, 14), 2.2, .75, 45, False),
}


# Opening view of the Gazebo window: camera x y z, looking at x y z. Others: from the route, back to the drone.
VIEW = {'lake_house': (-24, -31, 14, 1, -3, 8), 'factory_hall': (-14, -7, 2.8, 0, 2, 1), 'warehouse_hall': (3, 9, 4.6, -.5, -1, .5), 'small_house': (0, -8.5, 13, 0, -.3, 0),
        'river_pipeline': (-30, -26, 14, 10, 14, 0), 'solar_farm': (-34, -16, 12, 0, 12, 0), 'construction_site': (-17, -9, 7, 2, 1, 0)}


def flat_spots(pts, x, y, z0):
    """Places near (x, y) where the drone can stand: flat, near height z0. The closest one first."""
    p = pts[(abs(pts[:, 0] - x) < 14) & (abs(pts[:, 1] - y) < 14) & (abs(pts[:, 2] - z0) < 2.5)]
    tree = cKDTree(p[:, :2])
    steps = np.arange(-12, 12.1, .5)
    for edge, a, b in [(e, *q[1:]) for e in (.1, .25) for q in sorted((math.hypot(i, j), x + i, y + j) for i in steps for j in steps)]:
        z = p[tree.query_ball_point((a, b), .7), 2]
        if len(z) > 10:
            z = z[z < z.min() + 1.5]  # leave out a ceiling
            if z.max() - z.min() < edge:  # the drone tips over on the edge of a step
                yield a, b, float(z.max())


def flat_below(pts, p, tilt=.2):
    z = pts[(abs(pts[:, 0] - p[0]) < .55) & (abs(pts[:, 1] - p[1]) < .55) & (pts[:, 2] < p[2]) & (pts[:, 2] > p[2] - 3), 2]
    return len(z) > 10 and z.max() - z.min() < tilt


def build(name):
    res = RES.get(name, .4)
    about, (sx, sy, sz, yaw), (x0, x1, y0, y1), ceiling, margin, want, covered = WORLDS[name]
    pts, missing = meshmap.cloud(f'{HERE}/worlds/{name}.sdf', 0.15)
    pts = pts[(pts[:, 0] > x0 - 3) & (pts[:, 0] < x1 + 3) & (pts[:, 1] > y0 - 3) & (pts[:, 1] < y1 + 3)]
    zlo, zhi = max(float(np.percentile(pts[:, 2], .05)) - 1, sz - 30), min(float(pts[:, 2].max()) + 3, sz + 30)
    lo = np.array([x0, y0, zlo])
    shape = np.ceil((np.array([x1, y1, zhi]) - lo) / res).astype(int) + 1
    i = np.round((pts - lo) / res).astype(int)
    solid = np.zeros(shape, bool)
    solid[tuple(i[((i >= 0) & (i < shape)).all(1)].T)] = True
    d = np.minimum(ndimage.distance_transform_edt(~solid).astype('float32') * res, 5.0)
    grid = wl.MeshGrid(lo, res, d)

    # Height above the lowest surface of each column limits the route over open terrain.
    first = np.where(solid.any(2), solid.argmax(2), 0)
    height = (np.arange(shape[2])[None, None] - first[..., None]) * res
    free = (d >= margin) & (height > 0) & (height <= ceiling)
    if covered:
        free &= np.logical_or.accumulate(solid, 2) & np.logical_or.accumulate(solid[..., ::-1], 2)[..., ::-1]
    free[[0, -1]] = free[:, [0, -1]] = False
    for sx, sy, ground in flat_spots(pts, sx, sy, sz):  # the first one with free air right above it
        near = np.array(grid.idx((sx, sy, ground + margin + .5 * res + .2)))
        if free[tuple(near)]:
            break
    else:
        raise SystemExit(f'{name}: no place to take off')
    room = ndimage.label(free, np.ones((3, 3, 3)))[0]
    room = room == room[tuple(near)]
    ids = np.full(shape, -1, 'int32')
    where = np.argwhere(room)
    ids[room] = np.arange(len(where))
    rows, cols, w = [], [], []
    for off in [(a, b, c) for a in (-1, 0, 1) for b in (-1, 0, 1) for c in (-1, 0, 1) if (a, b, c) > (0, 0, 0)]:
        q = where + off
        ok = ((q >= 0) & (q < shape)).all(1)
        t = np.full(len(where), -1)
        t[ok] = ids[tuple(q[ok].T)]
        k = np.flatnonzero(t >= 0)
        rows.append(k), cols.append(t[k])
        w.append(np.linalg.norm(off) * res * (1 + .35 * np.maximum(0, 2.2 - d[tuple(where[k].T)])))
    g = coo_matrix((np.concatenate(w), (np.concatenate(rows), np.concatenate(cols))), (len(where),) * 2).tocsr()
    a = ids[tuple(near)]
    dist, pred = dijkstra(g, directed=False, indices=a, return_predecessors=True)
    dist[~np.isfinite(dist)] = 0
    reach = min(want * 1.15, dist.max() * .97)
    cand = np.flatnonzero((dist > reach * .9) & (dist <= reach))
    # Prefer a goal low above a floor, with a winding way there and many obstacles around it.
    c = where[cand]
    straight = np.linalg.norm((c - near) * res, axis=1)
    floor = np.stack([solid[c[:, 0], c[:, 1], np.maximum(c[:, 2] - k, 0)] for k in range(int(.8 / res), int(2.4 / res) + 1)]).any(0)
    busy = ndimage.uniform_filter((solid & (height > .8)).astype('float32'), int(10 / res))[tuple(c.T)]
    score = dist[cand] / np.maximum(straight, 5) + 3 * floor + 2 * busy / max(busy.max(), 1e-6)
    order = np.argsort(-score)
    _, one = np.unique((c[order, :2] * res // 1.5).astype(int), axis=0, return_index=True)  # the best of every 1.5 m square
    spots = order[np.sort(one)]
    spots = spots[floor[spots]][:250]
    b = next((cand[k] for tilt in (.1, .2, .35) for k in spots if flat_below(pts, c[k] * res + lo, tilt)), cand[order[0]])
    raw = [where[b]]
    while b != a:
        b = pred[b]
        raw.append(where[b])
    raw = [q * res + lo for q in raw[::-1]]
    route, k = [raw[0]], 0
    while k < len(raw) - 1:
        j = min(len(raw) - 1, k + int(24 / res))
        while j > k + 1 and not grid.line_free(raw[k], raw[j], margin):
            j -= 1
        route.append(raw[j])
        k = j
    if name in VIA:
        legs = [raw[0]]
        for x, y, h in VIA[name]:
            q = np.array(grid.idx((x, y, lo[2]))[:2] + (0,))
            q[2] = first[q[0], q[1]] + round(h / res)
            legs.append(where[np.argmin(((where - q) ** 2).sum(1))] * res + lo)
        route = grid.plan(legs, margin)
    route = [np.array([sx, sy, ground])] + route  # straight up first
    line = wl.resample(route)
    seen = cKDTree(line[::3]).query(pts, distance_upper_bound=2.5)[0] < 2.5
    close = np.unique((pts[seen] / .04).round().astype('int32'), axis=0) * np.float32(.04)
    grid.near, grid.route = close, line[::3]
    air = line[np.linalg.norm(line - line[0], axis=1) > 1.0]
    info = {'world': name, 'about': about, 'frame': 'Gazebo ENU, metres', 'start': [round(float(sx), 2), round(float(sy), 2), round(ground + .1, 2), yaw],
            'goal': [round(float(v), 2) for v in route[-1]], 'bounds': [lo.round(2).tolist(), [x1, y1, round(zhi, 2)]],
            'route': [[round(float(v), 2) for v in p] for p in route], 'route_length': round(float(np.linalg.norm(np.diff(line, axis=0), axis=1).sum()), 1),
            'route_clearance': round(float(grid.clearance(air).min()), 2), 'grid': f'{name}.npz', 'obstacles': [],
            'localization': 'truth' if covered or margin < 1 else 'gps', 'speed': 1.0 if margin < .6 else 1.5 if margin < .8 or name == 'factory_hall' else 2.5}
    eye = line[0] + (0, 0, 1.5)
    for q in line[::5]:
        if np.linalg.norm(q - line[0]) < 9 and grid.line_free(line[0] + (0, 0, 1.2), q, .3):
            eye = q
    info['view'] = [round(float(v), 2) for v in VIEW.get(name, (*eye, *line[0]))]
    with open(f'{HERE}/truth/{name}.json', 'w') as f:
        json.dump(info, f, separators=(',', ':'))
    np.savez_compressed(f'{HERE}/truth/{name}.npz', lo=lo, res=res, d=(d * 50).astype('uint8'), near=close)
    print(f"{name:18s} route {info['route_length']:5.1f} m, closest {info['route_clearance']:.2f} m, z {line[:, 2].min():.1f}..{line[:, 2].max():.1f}, "
          f"start {info['start']}, goal {info['goal']}, flat goal {flat_below(pts, route[-1])}, free {room.sum() * res ** 3:.0f} m3, unreadable {len(missing)}", flush=True)


if __name__ == '__main__':
    for w in sys.argv[1:] or WORLDS:
        build(w)
