#!/usr/bin/env python3
"""Generate the PX4 + Gazebo Harmonic drone test worlds.

  python3 generate_worlds.py                       all worlds, default seed
  python3 generate_worlds.py forest city --seed 7  a different forest and city

Writes next to this file: worlds/NAME.sdf, truth/NAME.json (obstacles, start, goal,
a collision-free reference route), and links each world into the PX4 worlds folder.
"""
import argparse
import json
import math
import os
import random

import numpy as np
from PIL import Image, ImageFilter

import worldlib as wl

HERE = os.path.dirname(os.path.abspath(__file__))
TEX = os.path.join(HERE, 'textures')
PX4_WORLDS = os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/worlds')
PI = math.pi


# ---------------------------------------------------------------- textures
def noise(n, rng, octaves=(4, 16, 64, 256), weights=(.35, .3, .2, .15)):
    out = np.zeros((n, n))
    for o, w in zip(octaves, weights):
        im = Image.fromarray((rng.random((o, o)) * 255).astype('uint8')).resize((n, n), Image.BICUBIC)
        out += w * np.asarray(im, float) / 255
    return out


def save_tex(name, arr):
    Image.fromarray(np.clip(arr, 0, 255).astype('uint8')).save(os.path.join(TEX, name + '.png'))


def make_textures():
    os.makedirs(TEX, exist_ok=True)
    rng, n = np.random.default_rng(1), 1024
    base = noise(n, rng)[..., None]
    fine = rng.random((n, n, 1))
    grey = lambda v, s, f=12: v + (base - .5) * s + (fine - .5) * f
    save_tex('grass', np.array([72, 104, 48]) * (.55 + .8 * base) + (fine - .5) * 46)
    save_tex('asphalt', grey(78, 50, 40) * np.ones(3))
    save_tex('rock', grey(1, 1.1, .25) * np.array([118, 106, 94]))
    save_tex('bark', np.array([96, 72, 50]) * (.6 + .8 * noise(n, rng, (8, 64, 256, 512))[..., None]))
    save_tex('leaves', np.array([54, 98, 44]) * (.45 + 1.1 * noise(n, rng, (32, 64, 128, 256))[..., None]))
    concrete = grey(165, 60, 16) * np.ones(3)
    concrete[::256] = concrete[:, ::256] = 95
    save_tex('concrete', concrete)
    card = np.array([176, 132, 84]) * (.85 + .3 * base)
    card[470:554] = np.array([205, 180, 140])
    card[700:860, 120:420] = 238
    for i in range(130, 410, 14):
        card[720:840, i:i + rng.integers(3, 10)] = 25
    save_tex('carton', card)
    brick = np.ones((n, n, 3)) * np.array([158, 78, 58]) * (.75 + .5 * base)
    for row in range(16):
        y = row * 64
        brick[y:y + 6] = 190
        for x in range((row % 2) * 64, n, 128):
            brick[y:y + 64, x:x + 6] = 190
    save_tex('brick', brick)
    for name, wall in (('facade_a', (188, 178, 160)), ('facade_b', (120, 134, 148)), ('facade_c', (166, 112, 92))):
        f = np.ones((n, n, 3)) * np.array(wall) * (.88 + .24 * base)
        for r in range(8):
            for c in range(8):
                lit = np.array([236, 214, 150]) if rng.random() < .18 else np.array([46, 62, 82]) * rng.uniform(.8, 1.5)
                f[r * 128 + 28:r * 128 + 104, c * 128 + 26:c * 128 + 102] = lit
        save_tex(name, f)
    yy, xx = np.mgrid[0:n, 0:n] // 128
    save_tex('checker', np.where(((xx + yy) % 2)[..., None], 235, 30) * np.ones(3))


COL = {'steel': (.45, .48, .52), 'orange': (.95, .42, .08), 'blue': (.12, .32, .75), 'red': (.8, .1, .1),
       'yellow': (.95, .8, .1), 'white': (.92, .92, .92), 'dark': (.12, .12, .13), 'green': (.1, .6, .25),
       'wood': (.5, .36, .22)}


def material(m):
    if m in COL:
        c = ' '.join(map(str, COL[m]))
        return (f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse><specular>.2 .2 .2 1</specular></material>')
    return ('<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>.05 .05 .05 1</specular>'
            f'<pbr><metal><albedo_map>{TEX}/{m}.png</albedo_map><roughness>.95</roughness><metalness>0</metalness>'
            '</metal></pbr></material>')


def geom(t, s):
    if t == 'box':
        return '<box><size>%.3f %.3f %.3f</size></box>' % tuple(s)
    if t == 'cyl':
        return '<cylinder><radius>%.3f</radius><length>%.3f</length></cylinder>' % tuple(s)
    if t == 'sph':
        return '<sphere><radius>%.3f</radius></sphere>' % s[0]
    return '<plane><normal>0 0 1</normal><size>%.3f %.3f</size></plane>' % tuple(s)


def pose(p, r=(0, 0, 0)):
    return '<pose>%.3f %.3f %.3f %.5f %.5f %.5f</pose>' % (*p, *r)


# ---------------------------------------------------------------- world builder
class World:
    def __init__(self, name, about, start, goal, ground='grass', ground_size=120, sun=True, ambient=.45, sky=(.7, .8, .92)):
        self.name, self.about, self.start, self.goal = name, about, start, goal
        self.ground, self.ground_size, self.sun, self.ambient, self.sky = ground, ground_size, sun, ambient, sky
        self.obs, self.parts, self.models, self.lights, self.cams = [], [], [], [], []
        self.wind, self.extra, self.n = None, {}, 0
        self.via, self.margin, self.res = [], .85, .5
        self.lo = self.hi = None

    def add(self, t, p, s, mat, r=(0, 0, 0), collide=True, visual=True, shadow=True):
        self.n += 1
        if visual:
            sh = '' if shadow else '<cast_shadows>false</cast_shadows>'
            self.parts.append(f'<visual name="v{self.n}">{pose(p, r)}{sh}<geometry>{geom(t, s)}</geometry>{material(mat)}</visual>')
        if collide:
            self.parts.append(f'<collision name="c{self.n}">{pose(p, r)}<geometry>{geom(t, s)}</geometry></collision>')
            self.obs.append({'t': t, 'p': [round(float(v), 4) for v in p], 'r': [round(float(v), 5) for v in r],
                             's': [round(float(v), 4) for v in s], 'mv': 0})

    def box(self, p, s, mat, **k): self.add('box', p, s, mat, **k)
    def cyl(self, p, rad, length, mat, **k): self.add('cyl', p, (rad, length), mat, **k)
    def sph(self, p, rad, mat, **k): self.add('sph', p, (rad,), mat, **k)

    def swept(self, t, p, s):
        self.obs.append({'t': t, 'p': list(map(float, p)), 'r': [0, 0, 0], 's': list(map(float, s)), 'mv': 1})

    def beam(self, a, b, rad, mat):
        """Cylinder from a to b (wires, logs, leaning trunks)."""
        a, b = np.asarray(a, float), np.asarray(b, float)
        d = b - a
        self.cyl((a + b) / 2, rad, np.linalg.norm(d), mat, r=(0, math.atan2(math.hypot(d[0], d[1]), d[2]), math.atan2(d[1], d[0])))

    def lamp(self, p, rng=16, power=.8):
        self.lights.append(f'<light name="lamp{len(self.lights)}" type="point">{pose(p)}<cast_shadows>false</cast_shadows>'
                           f'<diffuse>{power} {power} {power * .9} 1</diffuse><specular>.1 .1 .1 1</specular><attenuation><range>{rng}</range>'
                           '<constant>.4</constant><linear>.08</linear><quadratic>.01</quadratic></attenuation></light>')

    def cam(self, eye, at):
        d = np.asarray(at, float) - np.asarray(eye, float)
        self.cams.append((eye, (0, math.atan2(-d[2], math.hypot(d[0], d[1])), math.atan2(d[1], d[0]))))

    def sdf(self, preview=None):
        s, half = self.ground_size, self.ground_size / 2
        tiles = ''
        for i in range(6):
            for j in range(6):
                t = s / 6
                tiles += (f'<visual name="g{i}{j}">{pose((-half + t * (i + .5), -half + t * (j + .5), 0), (0, 0, PI / 2 * ((i * 7 + j * 3) % 4)))}'
                          f'<geometry>{geom("plane", (t, t))}</geometry>{material(self.ground)}</visual>')
        sun = ('<light name="sun" type="directional"><pose>0 0 200 0 0 0</pose><cast_shadows>true</cast_shadows>'
               '<diffuse>.9 .9 .88 1</diffuse><specular>.25 .25 .25 1</specular><direction>-.35 .45 -.82</direction></light>') if self.sun else ''
        wind = f'<wind><linear_velocity>{self.wind}</linear_velocity></wind>' if self.wind else ''
        a, k = self.ambient, ' '.join(map(str, self.sky))
        prev = ''
        if preview:
            prev = ('<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>'
                    '<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>')
            for i, (p, r) in enumerate(self.cams):
                prev += (f'<model name="cam{i}"><static>true</static>{pose(p, r)}<link name="l"><sensor name="c" type="camera">'
                         '<update_rate>2</update_rate><always_on>1</always_on><camera><horizontal_fov>1.15</horizontal_fov>'
                         '<image><width>1280</width><height>720</height></image><clip><near>.1</near><far>400</far></clip>'
                         f'<save enabled="true"><path>{preview}/{self.name}_{i}</path></save></camera></sensor></link></model>')
        return f'''<?xml version="1.0" encoding="UTF-8"?>
<!-- {self.about} Generated by generate_worlds.py -->
<sdf version="1.9">
  <world name="{self.name}">
    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>250</real_time_update_rate></physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene><grid>false</grid><ambient>{a} {a} {a} 1</ambient><background>{k} 1</background><shadows>true</shadows></scene>
    {wind}{prev}{sun}{''.join(self.lights)}
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>1 1</size></plane></geometry></collision>
      {tiles}
    </link></model>
    <model name="obstacles"><static>true</static><link name="link">
{chr(10).join(self.parts)}
    </link></model>
{chr(10).join(self.models)}
    <spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg><longitude_deg>8.546163739800146</longitude_deg><elevation>0</elevation></spherical_coordinates>
  </world>
</sdf>
'''

    def finish(self, seed):
        x, y, z, yaw = self.start
        first = (x, y, z + 1.5)
        grid = wl.Grid(self.obs, self.lo, self.hi, self.res)
        route = grid.plan([first] + self.via + [self.goal], self.margin)
        pts = wl.resample([(x, y, z)] + route)
        air = pts[pts[:, 2] > z + 1.0]
        info = {'world': self.name, 'about': self.about, 'seed': seed, 'frame': 'Gazebo ENU, metres',
                'start': [x, y, z, yaw], 'goal': list(map(float, self.goal)),
                'bounds': [list(map(float, self.lo)), list(map(float, self.hi))],
                'route': [[round(float(v), 3) for v in p] for p in [(x, y, z)] + route],
                'route_length': round(float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()), 1),
                'route_clearance': round(float(wl.clearance(self.obs, air).min()), 2), **self.extra, 'obstacles': self.obs}
        return info


# ---------------------------------------------------------------- the worlds
def forest(rng):
    w = World('forest_dense', 'Dense forest with leaning trunks, low canopy, rocks and fallen logs.', (-28, 0, 0, 0), (28, 2, 2.0))
    w.lo, w.hi = (-30, -18, 1.0), (30, 18, 3.5)
    trees = []
    for _ in range(6000):
        p = (rng.uniform(-30, 30), rng.uniform(-19, 19))
        if math.dist(p, (-28, 0)) < 3 or math.dist(p, (28, 2)) < 3 or any(math.dist(p, q) < 3.0 for q in trees):
            continue
        trees.append(p)
        if len(trees) >= 150:
            break
    for x, y in trees:
        h, r = rng.uniform(5, 8.5), rng.uniform(.12, .3)
        lean, d = math.radians(rng.uniform(0, 7)), rng.uniform(0, 2 * PI)
        top = (x + h * math.sin(lean) * math.cos(d), y + h * math.sin(lean) * math.sin(d), h * math.cos(lean))
        w.beam((x, y, -.1), top, r, 'bark')
        c = rng.uniform(1.1, 1.8)
        w.sph((top[0], top[1], top[2]), c, 'leaves')
        w.sph((top[0] + rng.uniform(-.8, .8), top[1] + rng.uniform(-.8, .8), top[2] + c * .8), c * .7, 'leaves')
    for _ in range(25):
        p = (rng.uniform(-26, 26), rng.uniform(-17, 17))
        w.sph((*p, rng.uniform(-.2, .1)), rng.uniform(.3, .9), 'rock')
    for _ in range(10):
        x, y, a, l = rng.uniform(-22, 22), rng.uniform(-15, 15), rng.uniform(0, PI), rng.uniform(3, 5)
        w.beam((x, y, .3), (x + l * math.cos(a), y + l * math.sin(a), rng.uniform(.4, 2.2)), .16, 'bark')
    w.extra['trees'] = len(trees)
    w.cam((-34, -24, 20), (2, 2, 0)), w.cam((-27, 0, 2.0), (0, 1, 2.2))
    return w


def warehouse(rng):
    L, W, H = 44, 26, 8
    w = World('warehouse_indoor', 'Closed warehouse: tall racks, 3 m aisles, columns and roof beams, for flight without GPS.',
              (-19, -10, 0, PI / 2), (19, 10, 1.8), ground='concrete', ground_size=60, sun=False, ambient=.55, sky=(.1, .1, .12))
    w.lo, w.hi, w.margin = (-21, -12, 1.0), (21, 12, 6.0), .9
    # One-sided planes face inwards, so the hall is closed inside but open to a camera outside.
    for p, s, rpy, n in (((0, W / 2, H / 2), (L, H), (PI / 2, 0, 0), 'y'), ((0, -W / 2, H / 2), (L, H), (-PI / 2, 0, 0), 'y'),
                         ((L / 2, 0, H / 2), (H, W), (0, -PI / 2, 0), 'x'), ((-L / 2, 0, H / 2), (H, W), (0, PI / 2, 0), 'x')):
        w.add('plane', p, s, 'brick', r=rpy, collide=False, shadow=False)
    w.add('plane', (0, 0, H), (L, W), 'steel', r=(PI, 0, 0), collide=False, shadow=False)
    for p, s in (((0, W / 2 + .1, H / 2), (L, .2, H)), ((0, -W / 2 - .1, H / 2), (L, .2, H)), ((L / 2 + .1, 0, H / 2), (.2, W, H)),
                 ((-L / 2 - .1, 0, H / 2), (.2, W, H)), ((0, 0, H + .1), (L, W, .2))):
        w.box(p, s, 'steel', visual=False)
    bay, depth, levels = 2.7, 1.1, (.15, 1.75, 3.35, 4.95)
    for row in range(5):
        y = -8 + row * 4.0
        for x0 in (-14.5, 2.0):
            for b in range(5):
                for sx in ((0, bay) if b == 4 else (0,)):
                    for sy in (-depth / 2, depth / 2):
                        w.box((x0 + b * bay + sx, y + sy, 2.8), (.1, .08, 5.6), 'blue')
                for z in levels:
                    w.box((x0 + (b + .5) * bay, y, z), (bay, depth, .08), 'orange')
                    if rng.random() < .75:
                        for k in range(2):
                            if rng.random() < .88:
                                sx, sy, sz = rng.uniform(.8, 1.15), rng.uniform(.7, 1.0), rng.uniform(.5, 1.25)
                                w.box((x0 + (b + .28 + .46 * k) * bay, y, z + .04 + sz / 2), (sx, sy, sz), 'carton')
    for x in (-20.5, 20.5):
        for y in (-6, 6):
            w.box((x, y, H / 2), (.35, .35, H), "yellow")
    for x in range(-16, 20, 8):
        w.box((x, 0, 7.1), (.25, W, .35), 'steel')
        w.cyl((x, -2, 6.3), .28, .35, 'white'), w.cyl((x, 6, 6.3), .28, .35, 'white')
    for x in (-14, 0, 14):
        w.lamp((x, -6, 6.6)), w.lamp((x, 6, 6.6))
    # Reference mission: sweep the aisles like an inventory scan.
    w.via = [(-17, -6, 2), (17.6, -6, 2.6), (17.6, -2, 3.4), (-16.3, -2, 3.4), (-16.3, 6, 2.6), (17.4, 6, 2.0)]
    w.cam((-30, -24, 24), (0, 0, 0)), w.cam((-19, -6, 2.4), (0, -6, 2.2))
    return w


def city(rng):
    w = World('city_canyon', 'City blocks with street canyons, sky bridges, wires and wind. The goal is a rooftop helipad.',
              (-39, -39, 0, 0), (26, 26, 0), ground='asphalt', ground_size=130)
    w.wind = '3 1.5 0'
    w.res, w.margin = .8, 1.3
    heights = {}
    for i in range(3):
        for j in range(3):
            c = (-26 + 26 * i, -26 + 26 * j)
            sx, sy, h = rng.uniform(12, 15), rng.uniform(12, 15), rng.uniform(12, 32)
            if (i, j) == (2, 2):
                sx, sy, h = 14, 14, 16
            heights[i, j] = h
            w.box((*c, .08), (18, 18, .16), 'concrete')
            w.box((*c, h / 2), (sx, sy, h), rng.choice(['facade_a', 'facade_b', 'facade_c']))
            if (i, j) != (2, 2):
                for _ in range(3):
                    s = rng.uniform(1, 2.5)
                    w.box((c[0] + rng.uniform(-4, 4), c[1] + rng.uniform(-4, 4), h + s / 2), (s, s, s), 'steel')
    top = heights[2, 2]
    w.cyl((26, 26, top + .03), 3.5, .06, 'checker')
    w.goal = (26, 26, top + 2.5)
    for (a, b, z) in (((-26, 0), (0, 0), 9), ((0, -26), (0, 0), 7), ((0, 0), (26, 0), 11), ((0, 0), (0, 26), 8)):
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, z)
        w.box(mid, (14, 2.4, 2.4) if a[1] == b[1] else (2.4, 14, 2.4), 'facade_b')
    for s in (-13, 13):
        for t in (-39, -13, 13, 39):
            w.cyl((s - 4.2, t - 4.2, 3), .1, 6, 'dark'), w.sph((s - 4.2, t - 4.2, 6.1), .25, 'yellow')
        for t in (-26, 0, 26):
            w.cyl((s - 5, t, 3.5), .12, 7, 'wood'), w.cyl((s + 5, t, 3.5), .12, 7, 'wood')
            for dz in (6.2, 6.8):
                w.beam((s - 5, t, dz), (s + 5, t, dz), .03, 'dark')
    for _ in range(26):
        s, t = rng.choice([-39, -13, 13, 39]) + rng.choice([-2.4, 2.4]), rng.uniform(-36, 40)
        p = (s, t) if rng.random() < .5 else (t, s)
        if math.dist(p, (-39, -39)) < 6:
            continue
        size = (1.8, 4.3, 1.4) if p[0] == s else (4.3, 1.8, 1.4)
        w.box((*p, .75), size, rng.choice(['red', 'blue', 'white', 'dark']))
    w.lo, w.hi = (-42, -42, 1.0), (42, 42, 21)
    w.extra['wind'] = [3, 1.5, 0]
    w.cam((-62, -62, 48), (0, 0, 6)), w.cam((-39, -39, 2.5), (-13, -30, 5))
    return w


def mine(rng):
    C = 4.0
    lower = [(i, 0, 0) for i in range(6)] + [(5, 1, 0), (5, 2, 0), (5, 3, 0), (4, 3, 0), (3, 3, 0), (1, 1, 0), (1, 2, 0), (3, 1, 0), (3, 2, 0)]
    upper = [(3, 3, 1), (3, 4, 1), (3, 5, 1), (4, 5, 1), (5, 5, 1), (6, 5, 1)]
    room = [(i, j, k) for i in (7, 8, 9) for j in (3, 4, 5) for k in (0, 1)]
    free = set(lower + upper + room + [(9, 2, 0), (9, 1, 0), (9, 0, 0)])
    at = lambda c: (c[0] * C - 18, c[1] * C - 10, c[2] * C + C / 2)
    s, g = at((0, 0, 0)), at((9, 0, 0))
    w = World('mine_tunnels', 'Dark mine: tunnel loop, dead end, vertical shaft to an upper level and a two-storey cavern.',
              (s[0], s[1], 0, 0), (g[0], g[1], 1.8), ground='rock', ground_size=70, sun=False, ambient=.6, sky=(.05, .05, .06))
    sides = (((1, 0, 0), (0, -PI / 2, 0)), ((-1, 0, 0), (0, PI / 2, 0)), ((0, 1, 0), (PI / 2, 0, 0)),
             ((0, -1, 0), (-PI / 2, 0, 0)), ((0, 0, 1), (PI, 0, 0)), ((0, 0, -1), (0, 0, 0)))
    for c in sorted(free):
        p = np.array(at(c))
        for n, rpy in sides:
            if tuple(np.add(c, n)) in free:
                continue
            n = np.array(n, float)
            face = p + n * C / 2
            ground_face = n[2] < 0 and c[2] == 0
            if not ground_face:
                w.add('plane', face, (C, C), 'rock', r=rpy, collide=False, shadow=False)
                w.box(face + n * .15, np.where(n != 0, .3, C), 'rock', visual=False)
            for _ in range(2):  # rough walls: boulders set into every face
                off = np.array([rng.uniform(-1.8, 1.8) if v == 0 else 0 for v in n])
                rad = rng.uniform(.35, .8)
                w.sph(face + off + n * rad * rng.uniform(.25, .6), rad, 'rock', shadow=False)
    for c in ((2, 0, 0), (4, 0, 0), (5, 2, 0), (5, 5, 1), (9, 1, 0)):  # timber frames
        x, y, z = at(c)
        along_x = c[1] in (0, 5)
        for e in (-1.7, 1.7):
            w.box((x, y + e, z) if along_x else (x + e, y, z), (.2, .2, C), 'wood')
        w.box((x, y, z + 1.8), (.2, 3.6, .2) if along_x else (3.6, .2, .2), 'wood')
    for x, y in ((at((7, 4, 0))[0] + 1.8, at((7, 4, 0))[1] - 1.5), (at((8, 5, 0))[0] + 1.6, at((8, 5, 0))[1] - 1.8)):
        w.cyl((x, y, C), .45, 2 * C, 'rock')
    for c in ((0, 0, 0), (3, 0, 0), (5, 2, 0), (3, 3, 0), (3, 5, 1), (6, 5, 1), (8, 4, 1), (9, 1, 0)):
        p = at(c)
        w.lamp((p[0], p[1], p[2] + 1.3), rng=13, power=1.0)
    w.lo, w.hi = (-20, -12, .9), (20, 12, 7.2)
    w.res, w.margin = .4, .85
    w.cam((-24, -34, 34), (0, 0, 0)), w.cam((at((7, 5, 0))[0], at((7, 5, 0))[1] + .6, 6.0), (at((9, 3, 0))[0], at((9, 3, 0))[1], 1.5))
    return w


def race(rng):
    a, b, n = 20, 11, 10
    ang = -2 * PI / n * .6
    start = (a * math.cos(ang), b * math.sin(ang))
    w = World('race_gates', 'Racing circuit: 10 gates at different heights, one of them a vertical dive.',
              (*start, 0, PI / 2), (*start, 1.8), ground_size=90)
    w.lo, w.hi, w.margin, w.res = (-25, -16, 1.0), (25, 16, 7.0), .8, .4
    gates, o, f = [], 2.2, .2
    for k in range(n):
        t = 2 * PI * k / n
        c = np.array([a * math.cos(t), b * math.sin(t), 3 + 1.4 * math.sin(2 * t) + rng.uniform(-.2, .2)])
        yaw, mat = math.atan2(b * math.cos(t), -a * math.sin(t)), ('red', 'blue', 'orange', 'green')[k % 4]
        dive = k == 5
        if dive:
            c[2] = 3.6
        nrm = np.array([0, 0, -1.0]) if dive else np.array([math.cos(yaw), math.sin(yaw), 0])
        side = np.array([-math.sin(yaw), math.cos(yaw), 0])
        up = np.array([math.cos(yaw), math.sin(yaw), 0]) if dive else np.array([0, 0, 1.0])
        e = (o + f) / 2
        for sgn in (-1, 1):
            w.box(c + side * sgn * e, (o + 2 * f, f, f) if dive else (f, f, o + 2 * f), mat, r=(0, 0, yaw))
            w.box(c + up * sgn * e, (f, o + 2 * f, f), 'checker' if not dive else mat, r=(0, 0, yaw))
            leg = c[2] - (0 if dive else o / 2 + f)
            q = c + side * sgn * e
            w.cyl((q[0], q[1], leg / 2), .05, leg, 'dark')
        gates.append({'id': k, 'center': c.round(3).tolist(), 'normal': nrm.round(4).tolist(), 'opening': o})
        d = 1.6
        w.via += [tuple(c - nrm * d), tuple(c + nrm * d)]
    for _ in range(14):
        t, s = rng.uniform(0, 2 * PI), rng.choice([.45, 1.55])
        x, y = a * s * math.cos(t), b * s * math.sin(t)
        h = rng.uniform(1.5, 4)
        w.cyl((x, y, h / 2), .25, h, 'yellow')
    w.extra['gates'] = gates
    w.cam((0, -34, 22), (0, 0, 1)), w.cam((start[0] + 1.5, start[1] - 5, 2.6), (17, 7, 3))
    return w


def moving(rng):
    w = World('moving_obstacles', 'Arena with orbiting pillars, rotating bars and swinging pendulums, for dynamic avoidance.',
              (-17, 0, 0, 0), (17, 0, 2.0), ground='concrete', ground_size=70)
    w.lo, w.hi, w.margin = (-19, -13, 1.0), (19, 13, 4.5), .9
    for p, s in (((0, 14, 1), (40, .3, 2)), ((0, -14, 1), (40, .3, 2)), ((20, 0, 1), (.3, 28, 2)), ((-20, 0, 1), (.3, 28, 2))):
        w.box(p, s, 'brick')
    ctl = lambda v: ('<plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">'
                     f'<joint_name>j</joint_name><initial_velocity>{v:.3f}</initial_velocity></plugin>')
    inertia = '<inertial><mass>5</mass><inertia><ixx>5</ixx><iyy>5</iyy><izz>5</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
    movers = []

    def body(name, p, shapes, axis, plugin='', tilt=0.0):
        """One moving link on a revolute joint fixed to the world."""
        g = ''.join(f'<visual name="v{i}">{pose(q, r)}<geometry>{geom(t, s)}</geometry>{material(m)}</visual>' +
                    (f'<collision name="c{i}">{pose(q, r)}<geometry>{geom(t, s)}</geometry></collision>' if hit else '')
                    for i, (t, q, r, s, m, hit) in enumerate(shapes))
        w.models.append(f'<model name="{name}">{pose(p, (tilt, 0, 0))}<link name="arm">{inertia if not tilt else inertia.replace("<mass>", "<pose>0 0 -3 0 0 0</pose><mass>")}{g}</link>'
                        f'<joint name="j" type="revolute"><parent>world</parent><child>arm</child><axis><xyz>{axis}</xyz>'
                        f'<limit><lower>-1e16</lower><upper>1e16</upper></limit><dynamics><damping>0</damping><friction>0</friction></dynamics></axis></joint>{plugin}</model>')

    for k, (x, y, R) in enumerate(((-9, 5.5, 3.0), (-9, -5.5, 3.2), (9, 5.5, 2.8), (9, -5.5, 3.2))):
        v = rng.uniform(.35, .7) * rng.choice([-1, 1])
        body(f'orbit{k}', (x, y, 0), [('cyl', (R, 0, 2.5), (0, 0, 0), (.3, 5), 'red', True), ('cyl', (-R, 0, 2.5), (0, 0, 0), (.3, 5), 'orange', True),
                                      ('cyl', (0, 0, .03), (0, 0, 0), (R, .03), 'dark', False)], '0 0 1', ctl(v))
        w.swept('cyl', (x, y, 2.5), (R + .3, 5))
        movers.append({'name': f'orbit{k}', 'kind': 'orbiting pillars', 'center': [x, y], 'radius': R, 'rad_s': round(v, 3)})
    for k, (x, y, z) in enumerate(((-1.5, 9, 1.6), (-1.5, -9, 2.6))):
        v = rng.uniform(.5, .9) * rng.choice([-1, 1])
        w.cyl((x, y, z / 2 - .1), .12, z - .2, 'dark')
        body(f'bar{k}', (x, y, z), [('box', (0, 0, 0), (0, 0, 0), (7, .25, .25), 'yellow', True)], '0 0 1', ctl(v))
        w.swept('cyl', (x, y, z), (3.52, .3))
        movers.append({'name': f'bar{k}', 'kind': 'rotating bar', 'center': [x, y, z], 'length': 7, 'rad_s': round(v, 3)})
    for k, x in enumerate((-3.5, 0.0, 3.5)):
        for sgn in (-1, 1):
            w.box((x, sgn * 4.2, 3.0), (.2, .2, 6), 'steel')
        w.box((x, 0, 6.05), (.25, 8.6, .2), 'steel')
        body(f'pendulum{k}', (x, 0, 5.8), [('cyl', (0, 0, -1.7), (0, 0, 0), (.03, 3.4), 'dark', True), ('sph', (0, 0, -3.7), (0, 0, 0), (.45,), 'red', True)],
             '1 0 0', tilt=math.radians((48, -42, 52)[k]))
        w.swept('box', (x, 0, 3.6), (.9, 7.0, 4.0))
        movers.append({'name': f'pendulum{k}', 'kind': 'pendulum', 'pivot': [x, 0, 5.8], 'length': 3.7})
    w.extra['moving'] = movers
    w.cam((-26, -22, 17), (0, 0, 1)), w.cam((-17, 0, 2.2), (0, 0, 2.5))
    return w


MAKERS = {'forest': forest, 'warehouse': warehouse, 'city': city, 'mine': mine, 'race': race, 'moving': moving}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('names', nargs='*', help='any of: ' + ' '.join(MAKERS))
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--preview', help='also write camera worlds that save pictures to this folder')
    a = ap.parse_args()
    bad = [n for n in a.names if n not in MAKERS]
    if bad:
        ap.error(f'unknown world {bad}, choose from {list(MAKERS)}')
    for d in ('worlds', 'truth'):
        os.makedirs(os.path.join(HERE, d), exist_ok=True)
    make_textures()
    for key in a.names or MAKERS:
        for attempt in range(20):  # a random layout can block the route: move to the next seed
            seed = a.seed + 1000 * attempt
            w = MAKERS[key](random.Random(f'{key}{seed}'))
            try:
                info = w.finish(seed)
                break
            except ValueError as e:
                print(f'{key}: seed {seed}: {e}')
        else:
            raise SystemExit(f'{key}: no flyable layout found')
        path = os.path.join(HERE, 'worlds', w.name + '.sdf')
        with open(path, 'w') as f:
            f.write(w.sdf())
        with open(os.path.join(HERE, 'truth', w.name + '.json'), 'w') as f:
            json.dump(info, f, indent=None, separators=(',', ':'))
        if a.preview:
            os.makedirs(a.preview, exist_ok=True)
            with open(os.path.join(a.preview, w.name + '.sdf'), 'w') as f:
                f.write(w.sdf(preview=a.preview))
        if os.path.isdir(PX4_WORLDS):
            link = os.path.join(PX4_WORLDS, w.name + '.sdf')
            if os.path.islink(link):
                os.remove(link)
            if not os.path.exists(link):
                os.symlink(path, link)
        print(f"{w.name:18s} {len(w.obs):4d} obstacles, route {info['route_length']:5.1f} m, closest {info['route_clearance']:.2f} m, seed {seed}")


if __name__ == '__main__':
    main()
