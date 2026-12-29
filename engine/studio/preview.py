#!/usr/bin/env python3
"""Make the light 3D model of a world that the app draws: python3 preview.py WORLD ...

Reads what Gazebo shows (not what it collides with), gives every triangle the colour of its texture
at that place, thins out dense meshes and writes data/NAME.mesh:
  uint32 length of the header, header (JSON), uint16 x,y,z per corner, uint8 r,g,b per triangle.
"""
import json
import os
import re
import struct
import sys
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import trimesh.exchange.dae
from PIL import Image
from scipy.spatial import cKDTree

_materials = trimesh.exchange.dae._parse_material
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import meshmap as mm  # noqa: E402  (switches material reading off, it is needed here)

trimesh.exchange.dae._parse_material = _materials
Image.MAX_IMAGE_PIXELS = None
BUDGET = 420_000  # triangles per world
GREY = np.array([176, 178, 176], float)
_tex, _raw = {}, {}


def small(im, key):
    """A tiny, blurred version of a texture: one triangle should not pick up a single dark pixel."""
    if key not in _tex:
        a = np.asarray(im.convert('RGBA').resize((48, 48), Image.BOX), float)
        w = a[..., 3:] / 255
        mean = (a[..., :3] * w).sum((0, 1)) / max(w.sum(), 1e-6)
        _tex[key] = a[..., :3] * w + mean * (1 - w)
    return _tex[key]


def paint(tex, uv, F):
    if uv is None or len(uv) == 0:
        return np.tile(tex.mean((0, 1)), (len(F), 1))
    c = np.nan_to_num(uv[F].mean(1)) % 1.0
    return tex[((1 - c[:, 1]) * 47.99).astype(int) % 48, (c[:, 0] * 47.99).astype(int) % 48]


def colour_of(text):
    v = [float(x) for x in (text or '').split()][:3]
    return np.clip(np.array(v) * 255, 0, 255) if len(v) == 3 else None


def sdf_paint(mat, base):
    """Texture or plain colour given in the SDF itself."""
    if mat is None:
        return None, None
    uri = mat.findtext('pbr/metal/albedo_map')
    p = mm.resolve(uri, base) if uri else None
    if p and os.path.exists(p):
        try:
            return small(Image.open(p), p), None
        except OSError:
            pass
    return None, colour_of(mat.findtext('diffuse')) if mat.find('diffuse') is not None else colour_of(mat.findtext('ambient'))


def parts_of(path, sub):
    """Triangles of a mesh file with a colour each, and the texture coordinates for a texture named in the SDF."""
    if path not in _raw:
        sc = trimesh.load(path, force='scene')
        k = 1.0
        if path.lower().endswith('.dae'):  # same unit rule as meshmap.load_mesh
            u = re.search(r'<unit[^>]*meter="([\d.eE+-]+)"', open(path, encoding='utf-8', errors='ignore').read(6000))
            k = float(u[1]) if u and getattr(sc, 'units', None) != 'applied' else 1.0
        _raw[path] = sc, k
    sc, k = _raw[path]
    for node in sc.graph.nodes_geometry:
        T, g = sc.graph[node]
        geo = sc.geometry[g]
        if not hasattr(geo, 'faces') or not len(geo.faces) or (sub and not (sub in (node, g) or g.startswith(sub) or node.startswith(sub))):
            continue
        V, F = trimesh.transform_points(geo.vertices, T) * k, np.asarray(geo.faces)
        uv, col = None, None
        try:
            if geo.visual.kind == 'texture':
                uv, m = geo.visual.uv, geo.visual.material
                im = getattr(m, 'baseColorTexture', None) or getattr(m, 'image', None)
                if im is not None:
                    col = paint(small(im, (path, g)), uv, F)
                else:
                    f = getattr(m, 'baseColorFactor', None)
                    f = m.main_color if f is None else f
                    col = np.tile(np.asarray(f, float)[:3] * (255 if np.max(f) <= 1 else 1), (len(F), 1))
            elif geo.visual.kind in ('face', 'vertex'):
                col = np.asarray(geo.visual.face_colors, float)[:, :3]
        except Exception:
            pass
        yield V, F, uv, col


class Scene:
    def __init__(self, lo, hi):
        self.lo, self.hi, self.items, self.shapes = np.asarray(lo, float), np.asarray(hi, float), [], {}

    def add(self, key, make, M):
        if key not in self.shapes:
            self.shapes[key] = [(V, F, c) for V, F, c in make() if len(F)]
        self.items.append((key, M))

    def visual(self, v, M, base):
        g = v.find('geometry')
        k = g[0] if g is not None and len(g) else None
        if k is None or (v.findtext('transparency') or '0').strip() in ('1', '1.0'):
            return
        M = M @ mm.mat(v.find('pose'))
        tex, plain = sdf_paint(v.find('material'), base)
        f = lambda t, d=None: [float(x) for x in (k.findtext(t) or d).split()]
        if k.tag == 'mesh':
            path = mm.resolve(k.findtext('uri'), base)
            if not path or not os.path.exists(path):
                return
            sub, centre = k.findtext('submesh/name'), (k.findtext('submesh/center') or '').strip() in ('1', 'true')
            scale = f('scale', '1 1 1')
            if re.search('water|wave|ocean', os.path.basename(path), re.I):
                plain, tex = np.array([74, 104, 116.]), None

            def make():
                P = list(parts_of(path, sub))
                mid = np.vstack([p[0][np.unique(p[1])] for p in P]) if P and centre else None
                off = (mid.min(0) + mid.max(0)) / 2 if centre and P else 0
                for V, F, uv, col in P:
                    c = paint(tex, uv, F) if tex is not None else np.tile(plain, (len(F), 1)) if plain is not None and (col is None or plain[2] == 116) else col
                    yield (V - off) * scale, F, c if c is not None else np.tile(GREY, (len(F), 1))
            return self.add((path, sub, centre, *scale, id(tex), tuple(plain) if plain is not None else 0), make, M)
        if k.tag == 'heightmap':
            X, Y, Z = mm.terrain(k, base, np.eye(4))
            n = [max(1, len(a) // 260) for a in (X, Y)]
            i, j = np.arange(0, len(X), n[0]), np.arange(0, len(Y), n[1])
            x, y = np.meshgrid(X[i], Y[j])
            q = np.arange(x.size).reshape(x.shape)
            a, b, c, d = q[:-1, :-1].ravel(), q[:-1, 1:].ravel(), q[1:, :-1].ravel(), q[1:, 1:].ravel()
            V, F = np.stack([x.ravel(), y.ravel(), Z[np.ix_(j, i)].ravel()], 1), np.vstack([np.stack([a, b, d], 1), np.stack([a, d, c], 1)])
            if os.path.exists(f'{base}/terrain.stl'):  # the shape that was checked in Gazebo, which places the picture of the terrain by its own rule
                m = trimesh.load(f'{base}/terrain.stl')
                V, F = np.asarray(m.vertices), np.asarray(m.faces)
            cols = []
            for t in k.findall('texture'):
                p = mm.resolve(t.findtext('diffuse') or '', base)
                if p and os.path.exists(p):
                    cols.append(small(Image.open(p), p).mean((0, 1)))
            low, high = (cols + [np.array([122, 138, 92.])])[0], (cols[1:] or cols or [np.array([150, 140, 120.])])[0]
            tri = V[F]
            if len(cols) > 1 and k.find('blend') is not None:  # Gazebo mixes the textures by height
                up, c = (tri[..., 2].mean(1) - V[:, 2].min())[:, None], np.tile(cols[0], (len(F), 1))
                for b, t in zip(k.findall('blend'), cols[1:]):
                    w = np.clip((up - float(b.findtext('min_height') or 0)) / max(float(b.findtext('fade_dist') or 0), .01), 0, 1)
                    c = c * (1 - w) + t * w
                return self.add(('hm', base, id(k)), lambda: [(V, F, c)], M)
            nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
            steep = np.clip((1 - np.abs(nrm[:, 2]) / np.maximum(np.linalg.norm(nrm, axis=1), 1e-9)) * 4, 0, 1)[:, None]
            return self.add(('hm', base, id(k)), lambda: [(V, F, low * (1 - steep) + high * steep)], M)
        if k.tag == 'box':
            m = trimesh.creation.box(f('size'))
        elif k.tag == 'cylinder':
            m = trimesh.creation.cylinder(f('radius')[0], f('length')[0], sections=20)
        elif k.tag == 'sphere':
            m = trimesh.creation.icosphere(2, f('radius')[0])
        elif k.tag == 'plane':
            s = f('size', '100 100')
            m = trimesh.creation.box([s[0], s[1], .01])
        else:
            return
        c = plain if plain is not None else tex.mean((0, 1)) if tex is not None else GREY
        V, F = np.asarray(m.vertices), np.asarray(m.faces)
        self.add((k.tag, V.tobytes(), tuple(c)), lambda: [(V, F, np.tile(c, (len(F), 1)))], M)

    def walk(self, model, T, base):
        if (model.get('name') or '').lower() in ('sky', 'skydome', 'sky_dome'):
            return
        for link in model.findall('link'):
            L = T @ mm.mat(link.find('pose'))
            for v in link.findall('visual'):
                try:
                    self.visual(v, L, base)
                except Exception as e:
                    print('  skipped', v.get('name'), repr(e)[:120], file=sys.stderr)
        for sub in model.findall('model'):
            self.walk(sub, T @ mm.mat(sub.find('pose')), base)
        for inc in model.findall('include'):
            d = mm.resolve(inc.findtext('uri').strip(), base)
            if not d or not os.path.isdir(d) or (inc.findtext('name') or '').lower() == 'sky':
                continue
            if d not in mm._model:
                mm.include(inc, T, base, 50.0, np.random.default_rng(0), [], [], 'none')  # only reads the file
            m = mm._model.get(d)
            if m is not None:
                self.walk(m, T @ (mm.mat(inc.find('pose')) if inc.find('pose') is not None else mm.mat(m.find('pose'))), d)

    def cut(self, V, F, C):
        """Keep what lies in the box around the flying area; cut very large triangles at its sides."""
        lo, hi = self.lo[:2] - 45, self.hi[:2] + 45
        P = V[F]
        big = (P.max(1) - P.min(1)).max(1) > 40
        mid = P.mean(1)[:, :2]
        keep = ~big & ((mid > lo) & (mid < hi)).all(1) & (P[..., 2].min(1) < self.hi[2] + 60) & (P[..., 2].max(1) > self.lo[2] - 40)
        out, col = [P[keep]], [C[keep]]
        for c in np.unique(C[big].round(), axis=0) if big.any() else []:
            v, f = V, F[big & (np.abs(C - c).max(1) <= .51)]
            for n, o in (((1, 0, 0), (lo[0], 0, 0)), ((-1, 0, 0), (hi[0], 0, 0)), ((0, 1, 0), (0, lo[1], 0)), ((0, -1, 0), (0, hi[1], 0))):
                if len(f):
                    v, f = trimesh.intersections.slice_faces_plane(v, f, n, o)[:2]
            if len(f):
                out.append(v[f]), col.append(np.tile(c, (len(f), 1)))
        return np.concatenate(out), np.concatenate(col)

    def thin(self, budget):
        """Fills self.light: every shape with fewer triangles, so that all of them together keep to the budget."""
        import fast_simplification
        total = sum(len(F) for key, _ in self.items for _, F, _ in self.shapes[key])
        ratio = min(1.0, budget / max(total, 1))
        thin = self.light = {}
        for key, parts in self.shapes.items():
            thin[key] = []
            for V, F, C in parts:
                if ratio < .9 and len(F) > 400:
                    v, back = np.unique((V / 1e-4).round().astype('int64'), axis=0, return_inverse=True)  # join seams first
                    f = back.reshape(-1)[F]
                    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
                    want = max(ratio, 300 / len(F))
                    v2, f2 = fast_simplification.simplify((v * 1e-4).astype('float32'), f.astype('int32'), target_reduction=float(1 - want))
                    if len(f2):
                        near = cKDTree(V[F].mean(1)).query(v2[f2].mean(1), workers=2)[1]
                        V, F, C = v2.astype(float), f2, C[near]
                thin[key].append((V, F, C))
        return total

    def build(self):
        total = self.thin(BUDGET)
        tri, col = [], []
        for key, M in self.items:
            for V, F, C in self.light[key]:
                t, c = self.cut(V @ M[:3, :3].T + M[:3, 3], F, C)
                tri.append(t.astype('float32')), col.append(c)
        return np.concatenate(tri), np.clip(np.concatenate(col), 0, 255).astype('uint8'), total


def make(name, out=None):
    info = json.load(open(f'{ROOT}/truth/{name}.json'))
    sc = Scene(*info['bounds'])
    sdf = f'{ROOT}/worlds/{name}.sdf'
    world = ET.parse(sdf).getroot().find('world')
    sc.walk(world, np.eye(4), os.path.dirname(os.path.realpath(sdf)))
    tri, col, total = sc.build()
    lo = tri.min((0, 1))
    size = float((tri.max((0, 1)) - lo).max())
    q = ((tri - lo) / size * 65535).round().astype('<u2')
    head = json.dumps({'n': len(tri), 'lo': lo.round(4).tolist(), 'scale': size / 65535}).encode()
    head += b' ' * (-len(head) % 4)
    os.makedirs(f'{HERE}/data', exist_ok=True)
    out = out or f'{HERE}/data/{name}.mesh'
    with open(out, 'wb') as f:
        f.write(struct.pack('<I', len(head)) + head + q.tobytes() + col.tobytes())
    print(f'{name}: {total} -> {len(tri)} triangles, {os.path.getsize(out) / 1e6:.1f} MB', flush=True)


if __name__ == '__main__':
    for w in sys.argv[1:]:
        make(w)
