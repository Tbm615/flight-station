#!/usr/bin/env python3
"""Check that the obstacles used for scoring match what Gazebo's physics really collides with.

Drops small balls all over a world and measures how far each one rests from the known surfaces.
  python3 probe_world.py lake_house [number of balls]
"""
import os, subprocess, sys, time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import cKDTree
import import_worlds as iw, meshmap as mm, worldlib as wl
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node

H, w, N, R = iw.HERE, sys.argv[1], int(sys.argv[2]) if len(sys.argv) > 2 else 200, 0.1
os.environ['GZ_PARTITION'], os.environ['GZ_SIM_RESOURCE_PATH'] = 'probe_' + w, iw.RESOURCES
info = wl.load(f'{H}/truth/{w}.json'); g = info['mesh']; rng = np.random.default_rng(1)
pts, _ = mm.cloud(f'{H}/worlds/{w}.sdf', 0.08 if w in ('small_house', 'warehouse_hall', 'factory_hall', 'construction_site') else 0.15)
line = wl.resample(info['route'], 0.5)
p = line[rng.integers(len(line), size=N * 30)] + rng.normal(0, [4, 4, 1.2], (N * 30, 3))
(x0, y0, _), (x1, y1, _) = info['bounds']
p = p[(p[:, 0] > x0 + 1) & (p[:, 0] < x1 - 1) & (p[:, 1] > y0 + 1) & (p[:, 1] < y1 - 1)]
p = p[(g.at(p) > .5)]
keep = []
for q in p:  # balls must not touch each other
    if len(keep) < N and all(np.linalg.norm(q[:2] - k[:2]) > .35 for k in keep):
        keep.append(q)
root = ET.parse(f'{H}/worlds/{w}.sdf'); world = root.getroot().find('world')
for i, q in enumerate(keep):
    world.append(ET.fromstring(f'<model name="ball{i}"><pose>{q[0]} {q[1]} {q[2]} 0 0 0</pose><link name="l"><inertial><mass>.2</mass><inertia><ixx>.0008</ixx><iyy>.0008</iyy><izz>.0008</izz></inertia></inertial>'
                               f'<collision name="c"><geometry><sphere><radius>{R}</radius></sphere></geometry></collision></link></model>'))
f = f'/tmp/probe_{w}.sdf'; root.write(f)
last = {}
node = Node(); node.subscribe(Pose_V, f'/world/{w}/dynamic_pose/info', lambda m: last.update({q.name: (q.position.x, q.position.y, q.position.z) for q in m.pose if q.name.startswith('ball')}))
sim = subprocess.Popen(['gz', 'sim', '-s', '-r', f], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
t = time.time()
while not last and time.time() - t < 60:
    time.sleep(.2)
snap = lambda: np.array([last.get(f'ball{i}', (0, 0, 0)) for i in range(len(keep))])
t1, old = time.time(), snap()
while time.time() - t1 < 45:  # until the balls lie still
    time.sleep(1.5)
    new = snap(); move = np.linalg.norm(new - old, axis=1); old = new
    if time.time() - t1 > 5 and np.mean(move[new[:, 2] > g.lo[2] - 1] < .02) > .97:
        break
end = old; os.killpg(sim.pid, 9); os.remove(f)
if not len(end):
    sys.exit(f'{w}: no poses')
d = cKDTree(pts).query(end)[0]
ok = (d > R - .06) & (d < R + .06)
fell = end[:, 2] < g.lo[2] - 1
print(f'{w:18s} balls {len(end)}, resting on a known surface {ok.sum()}, fell out of the world {fell.sum()}, elsewhere {(~ok & ~fell).sum()}, settled after {time.time() - t1:.0f} s', [np.append(e, r).round(2).tolist() for e, r in zip(end[~ok & ~fell], d[~ok & ~fell])][:4], flush=True)
os._exit(0)
