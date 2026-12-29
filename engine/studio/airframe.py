#!/usr/bin/env python3
"""The drone as the app shows it, read from its Gazebo model: python3 airframe.py DRONE ...

Writes data/drones/NAME.mesh in the format of preview.py, and a picture NAME.jpg. Positions are relative to the body (base_link). The header also has
  low      how far the feet are below the body
  origin   how far the origin of the Gazebo model is below the body
  radius   centre to the outermost point
  spin     the propellers: hub, direction, and which triangles belong to each
  boxes    the shapes that collide in Gazebo: 4x4 matrix (row by row), size, round"""
import hashlib
import json
import math
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw

import preview
from preview import mm

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/models')
DRONES = f'{os.path.dirname(HERE)}/drones'


def folder(key):
    return next((d for d in (f'{DRONES}/{key}', f'{MODELS}/{key}') if os.path.exists(f'{d}/model.sdf')), None)


class Airframe(preview.Scene):
    def __init__(self, sdf):
        super().__init__([-9] * 3, [9] * 3)
        self.links, self.owner, self.hits, self.turn, self.link = {}, [], [], {}, None
        self.walk(ET.parse(sdf).getroot().find('model'), np.eye(4), os.path.dirname(os.path.realpath(sdf)))
        self.base = np.linalg.inv(self.links.get('base_link', next(iter(self.links.values()))))

    def walk(self, model, T, base):
        for inc in model.findall('include'):  # first: other links are placed relative to what is included
            u = inc.find('uri')
            if '://' not in u.text:  # PX4 leaves the scheme out in places
                u.text = 'model://' + u.text.strip()
            d = mm.resolve(u.text, base)
            if d and os.path.isdir(d):
                if d not in mm._model:
                    mm.include(inc, T, base, 50.0, np.random.default_rng(0), [], [], 'none')  # only reads the file
                m = mm._model.get(d)
                if m is not None:
                    self.walk(m, T @ (mm.mat(inc.find('pose')) if inc.find('pose') is not None else mm.mat(m.find('pose'))), d)
        for link in model.findall('link'):
            p = link.find('pose')
            at = self.links.get(p.get('relative_to')) if p is not None else None
            L = (T if at is None else at) @ mm.mat(p)
            self.link = link.get('name')
            self.links[self.link] = L
            for v in link.findall('visual'):
                n = len(self.items)
                try:
                    self.visual(v, L, base)
                except Exception as e:
                    print('  skipped', v.get('name'), repr(e)[:120], file=sys.stderr)
                self.owner += [self.link] * (len(self.items) - n)
            for c in link.findall('collision'):
                g = c.find('geometry')
                if g is not None and len(g):
                    self.hits.append((self.link, L @ mm.mat(c.find('pose')), g[0]))
        for sub in model.findall('model'):
            self.walk(sub, T @ mm.mat(sub.find('pose')), base)
        for p in model.findall('plugin'):
            if p.find('turningDirection') is not None:
                self.turn[p.findtext('linkName').strip()] = 1 if 'ccw' in p.findtext('turningDirection') else -1

    def parts(self):
        """Triangles, colours and link of everything that can be seen."""
        self.thin(120_000)
        tri, col, own = [], [], []
        for (key, M), link in zip(self.items, self.owner):
            M = self.base @ M
            for V, F, C in self.light[key]:
                tri.append((V @ M[:3, :3].T + M[:3, 3])[F]), col.append(C), own.append(link)
        return tri, col, own

    def boxes(self):
        out = []
        for link, M, g in self.hits:
            f = lambda t: [float(x) for x in g.findtext(t).split()]
            M, round_ = self.base @ M, False
            if g.tag == 'box':
                size = f('size')
                if link in self.turn:  # a turning blade sweeps a disc
                    size, round_ = [max(size), max(size), size[2]], True
            elif g.tag == 'cylinder':
                size, round_ = [2 * f('radius')[0]] * 2 + f('length'), True
            elif g.tag == 'sphere':
                size, round_ = [2 * f('radius')[0]] * 3, True
            elif g.tag == 'mesh':
                p = mm.resolve(g.findtext('uri'), folder('x500_base'))
                P = [V[np.unique(F)] for V, F, *_ in preview.parts_of(p, None)] if p and os.path.exists(p) else []
                if not P:
                    continue
                v = np.concatenate(P) * [float(x) for x in (g.findtext('scale') or '1 1 1').split()]
                size, mid = np.ptp(v, axis=0).tolist(), np.eye(4)
                mid[:3, 3] = (v.max(0) + v.min(0)) / 2
                M = M @ mid
            else:
                continue
            out.append({'at': M.round(4).ravel().tolist(), 'size': [round(s, 4) for s in size], 'round': round_, 'blade': link in self.turn})
        return out


def picture(T, C, out, w=640, h=360):
    """A picture for the library: the drone from the front left, a little from above."""
    a, e, k = math.radians(-38), math.radians(24), 2
    right, up = np.array([math.sin(-a), math.cos(a), 0]), None
    to = np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)])  # towards the viewer
    up = np.cross(to, right)
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    n *= np.where(n @ to < 0, -1, 1)[:, None]
    light = .42 + .2 * n[:, 2] + .75 * np.maximum(n @ np.array([.35, -.25, .9]) / 1.0, 0)
    c = np.clip(((C / 255.0) ** 2.2 + .02) * light[:, None], 0, 1) ** (1 / 2.2) * 255
    x, y = T @ right, T @ up
    s = min(w * .86 / np.ptp(x), h * .8 / np.ptp(y)) * k
    X, Y = (x - (x.max() + x.min()) / 2) * s + w * k / 2, h * k / 2 - (y - (y.max() + y.min()) / 2) * s
    im = Image.new('RGB', (w * k, h * k), (216, 226, 234))
    d = ImageDraw.Draw(im)
    for i in np.argsort((T @ to).max(1)):
        d.polygon([(X[i, 0], Y[i, 0]), (X[i, 1], Y[i, 1]), (X[i, 2], Y[i, 2])], fill=tuple(int(v) for v in c[i]))
    im.resize((w, h), Image.LANCZOS).save(out, quality=88)


def header(path):
    with open(path, 'rb') as f:
        return json.loads(f.read(struct.unpack('<I', f.read(4))[0]))


def make(key):
    """Returns the path of the mesh file; makes it again when the model has changed."""
    if not re.fullmatch(r'\w+', key):
        return None
    d, out = folder(key), f'{HERE}/data/drones/{key}.mesh'
    if not d:
        return None
    code = b''.join(open(f'{HERE}/{n}.py', 'rb').read() for n in ('airframe', 'preview'))
    made = f"{os.path.getmtime(f'{d}/model.sdf')} {hashlib.md5(code).hexdigest()}"  # from this model, by this version of the engine
    if os.path.exists(out) and os.path.exists(out[:-5] + '.jpg') and header(out).get('made') == made:
        return out
    a = Airframe(f'{d}/model.sdf')
    tri, col, own = a.parts()
    order = sorted(range(len(tri)), key=lambda i: (own[i] in a.turn, own[i]))  # the body first, then one propeller after the other
    spin, n, body = [], 0, 0
    for i in order:
        k = len(tri[i])
        if own[i] in a.turn:
            if not spin or spin[-1]['link'] != own[i]:
                spin.append({'link': own[i], 'hub': (a.base @ a.links[own[i]])[:3, 3].round(4).tolist(), 'way': a.turn[own[i]], 'from': n, 'n': 0})
            spin[-1]['n'] += k
        else:
            body += k
        n += k
    T, C = np.concatenate([tri[i] for i in order]), np.clip(np.concatenate([col[i] for i in order]), 0, 255).astype('uint8')
    boxes = a.boxes()
    corners = [np.array(b['at']).reshape(4, 4) @ np.array([*(np.array(b['size']) / 2 * s), 1]) for b in boxes for s in np.stack(np.meshgrid(*[[-1, 1]] * 3), -1).reshape(-1, 3)]
    low = -min([c[2] for c in corners] or [T[..., 2].min()])
    os.makedirs(os.path.dirname(out), exist_ok=True)
    picture(T, C, out[:-5] + '.jpg')
    lo = T.min((0, 1))
    size = float((T.max((0, 1)) - lo).max())
    q = ((T - lo) / size * 65535).round().astype('<u2')
    head = json.dumps({'made': made, 'n': len(T), 'lo': lo.round(5).tolist(), 'scale': size / 65535, 'low': round(float(low), 3), 'origin': round(float(-a.base[2, 3]), 3), 'radius': round(float(np.hypot(T[..., 0], T[..., 1]).max()), 3), 'body': body, 'spin': spin, 'boxes': boxes}).encode()
    head += b' ' * (-len(head) % 4)
    with open(out + '.new', 'wb') as f:
        f.write(struct.pack('<I', len(head)) + head + q.tobytes() + C.tobytes())
    os.replace(out + '.new', out)
    return out


if __name__ == '__main__':
    for k in sys.argv[1:]:
        h = header(make(k))
        print(k, {**h, 'spin': [(s['hub'], s['way'], s['n']) for s in h['spin']], 'boxes': len(h['boxes'])}, flush=True)
