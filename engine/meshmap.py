"""Read the collision geometry of a Gazebo world (meshes included) as a cloud of surface points."""
import glob, math, os, re
import xml.etree.ElementTree as ET

import numpy as np
import trimesh
import trimesh.exchange.dae
from PIL import Image

import import_worlds as iw
from worldlib import rot

FUEL = os.path.expanduser('~/.gz/fuel')
ROOTS = iw.RESOURCES.split(':') + [os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/models')]
_mesh, _model = {}, {}
trimesh.exchange.dae._parse_material = lambda *a, **k: None  # only shapes matter here, skip textures


def resolve(uri, base):
    uri = uri.strip()
    m = re.match(r'https?://fuel\.[\w.]+/1\.0/([^/]+)/models/([^/]+)(?:/(\d+|tip))?(?:/files)?/?(.*)', uri)
    if m:
        d = f"{m[1].lower()}/models/{m[2].replace('%20', ' ').lower()}"
        v = sorted((p for h in ('fuel.gazebosim.org', 'fuel.ignitionrobotics.org') for p in glob.glob(glob.escape(f'{FUEL}/{h}/{d}') + '/*/')), key=lambda p: int(os.path.basename(p[:-1])) if os.path.basename(p[:-1]).isdigit() else -1)
        return os.path.join(v[-1], m[4]) if v else None
    if uri.startswith('model://') or uri.startswith('package://'):
        rel = uri.split('://', 1)[1]
        for r in ROOTS:
            if os.path.exists(os.path.join(r, rel)):
                return os.path.join(r, rel)
        inside = os.path.join(base, rel.split('/', 1)[1]) if '/' in rel else None
        return inside if inside and os.path.exists(inside) else None
    p = uri.replace('file://', '')
    return p if os.path.isabs(p) else os.path.join(base, p)


def mat(el):
    T = np.eye(4)
    if el is not None and (el.text or '').strip():
        v = [float(x) for x in el.text.split()]
        if el.get('degrees') == 'true':
            v[3:] = [math.radians(a) for a in v[3:]]
        T[:3, :3], T[:3, 3] = rot(v[3:]), v[:3]
    return T


def load_mesh(path, sub):
    if (path, sub) in _mesh:
        return _mesh[path, sub]
    sc = trimesh.load(path, force='scene', skip_materials=True)
    parts = []
    for node in sc.graph.nodes_geometry:
        T, g = sc.graph[node]
        geo = sc.geometry[g]
        if hasattr(geo, 'faces') and len(geo.faces) and (not sub or sub in (node, g) or g.startswith(sub) or node.startswith(sub)):
            c = geo.copy()
            c.apply_transform(T)
            parts.append((c.vertices, c.faces))
    n, V, F = 0, [], []
    for v, f in parts:
        V.append(v), F.append(f + n)
        n += len(v)
    out = (np.vstack(V), np.vstack(F)) if V else (np.zeros((0, 3)), np.zeros((0, 3), int))
    if path.lower().endswith('.dae') and len(out[0]):
        head = open(path, encoding='utf-8', errors='ignore').read(6000)
        u = re.search(r'<unit[^>]*meter="([\d.eE+-]+)"', head)
        k = float(u[1]) if u else 1.0
        ext = getattr(sc, 'units', None)
        if k != 1.0 and ext != 'applied':
            out = (out[0] * k, out[1])
    _mesh[path, sub] = out
    return out


def sample(V, F, step, rng):
    """Even random points on triangles, about one per step x step."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) / 2
    n = rng.poisson(np.minimum(area / step ** 2 * 1.5, 4e5))
    i = np.repeat(np.arange(len(F)), n)
    u, v = rng.random((2, len(i), 1))
    flip = (u + v > 1)
    u, v = np.where(flip, 1 - u, u), np.where(flip, 1 - v, v)
    return np.vstack([a[i] + u * (b[i] - a[i]) + v * (c[i] - a[i]), V[np.unique(F)] if len(F) < 4e5 else V[:0]])


def geometry(g, base, step, rng):
    k = g[0] if len(g) else None
    if k is None:
        return None
    f = lambda t, d=None: [float(x) for x in (k.findtext(t) or d).split()]
    if k.tag == 'mesh':
        path = resolve(k.findtext('uri'), base)
        if not path or not os.path.exists(path):
            return ('missing', k.findtext('uri'))
        sm = k.find('submesh')
        V, F = load_mesh(path, sm.findtext('name') if sm is not None else None)
        if sm is not None and (sm.findtext('center') or '').strip() in ('1', 'true') and len(V):
            V = V - (V.min(0) + V.max(0)) / 2
        return sample(V * f('scale', '1 1 1'), F, step, rng) if len(F) else None
    if k.tag == 'box':
        m = trimesh.creation.box(f('size'))
    elif k.tag == 'cylinder':
        m = trimesh.creation.cylinder(f('radius')[0], f('length')[0], sections=20)
    elif k.tag == 'sphere':
        m = trimesh.creation.icosphere(2, f('radius')[0])
    elif k.tag == 'plane':
        sx, sy = [min(v, 120) for v in f('size', '100 100')]
        sx, sy = (120, 120) if max(sx, sy) <= 1 else (sx, sy)  # collision planes are infinite
        x, y = np.meshgrid(np.arange(-sx / 2, sx / 2, step), np.arange(-sy / 2, sy / 2, step))
        return np.stack([x.ravel(), y.ravel(), np.zeros(x.size)], 1)
    else:
        return None
    return sample(np.asarray(m.vertices), np.asarray(m.faces), step, rng)


def terrain(h, base, M):
    """Heightmap image as x and y axes and heights (terrain that is moved, not turned)."""
    size = np.array([float(v) for v in h.findtext('size').split()])
    pos = np.array([float(v) for v in (h.findtext('pos') or '0 0 0').split()]) + M[:3, 3]
    a = np.array(Image.open(resolve(h.findtext('uri'), base)))
    a = (a if a.ndim == 2 else a[..., 0])[::-1] / (255.0 if a.dtype == np.uint8 else 65535.0)
    axis = lambda k, n: pos[k] + size[k] * (np.arange(n) / (n - 1) - .5)
    return axis(0, a.shape[1]), axis(1, a.shape[0]), a * size[2] + pos[2]


def walk(model, T, base, step, rng, out, miss, kind):
    for link in model.findall('link'):
        L = T @ mat(link.find('pose'))
        items = link.findall(kind)
        for c in items:
            g = c.find('geometry')
            p = geometry(g, base, step, rng) if g is not None else None
            if isinstance(p, tuple):
                miss.append(p[1])
            elif p is not None and len(p):
                M = L @ mat(c.find('pose'))
                out.append((p @ M[:3, :3].T + M[:3, 3]).astype('float32'))
    for sub in model.findall('model'):
        walk(sub, T @ mat(sub.find('pose')), base, step, rng, out, miss, kind)
    for inc in model.findall('include'):
        include(inc, T, base, step, rng, out, miss, kind)


def include(inc, T, base, step, rng, out, miss, kind):
    uri = inc.findtext('uri').strip()
    d = resolve(uri, base)
    if not d or not os.path.isdir(d):
        return miss.append(uri)
    if d not in _model:
        cfg = os.path.join(d, 'model.config')
        names = [e.text.strip() for e in ET.fromstring(open(cfg, encoding='utf-8', errors='ignore').read().lstrip('\ufeff \t\r\n').encode()).findall('sdf')] if os.path.exists(cfg) else ['model.sdf']
        text = re.sub(r'<(/?)(\w+):(\w+)', r'<\1\2_\3', open(os.path.join(d, names[-1]), encoding='utf-8', errors='ignore').read().lstrip('\ufeff \t\r\n'))
        _model[d] = ET.fromstring(re.sub(r'(\s)(\w+):(\w+)=', r'\1\2_\3=', text).encode()).find('model')
    m = _model[d]
    if m is not None:
        P = mat(inc.find('pose')) if inc.find('pose') is not None else mat(m.find('pose'))
        walk(m, T @ P, d, step, rng, out, miss, kind)


def cloud(sdf, step=0.2, kind='collision'):
    """Points on every solid surface of the world, and the list of files that could not be read."""
    rng, out, miss = np.random.default_rng(0), [], []
    world = ET.parse(sdf).getroot().find('world')
    walk(world, np.eye(4), os.path.dirname(os.path.realpath(sdf)), step, rng, out, miss, kind)
    return (np.vstack(out) if out else np.zeros((0, 3), 'float32')), miss
