#!/usr/bin/env python3
"""Adds a world: python3 importer.py KEY NAME SOURCE OPTIONS

SOURCE is a folder (a Gazebo world, a Gazebo model or a 3D file with its textures) or a link to Gazebo Fuel.
Lines that start with '>> ' are progress, '!! ' is the reason of a failure; the app shows both.
"""
import glob
import json
import math
import os
import re
import shutil
import subprocess
import sys
import urllib.parse
from concurrent.futures import ThreadPoolExecutor

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
MESHES = ('.glb', '.gltf', '.obj', '.dae', '.stl', '.ply')
REACH = 90  # m from the middle of the map that the drone can use
SHELL = '''<?xml version="1.0"?><sdf version="1.9"><world name="{key}">
<scene><ambient>.65 .67 .7 1</ambient><background>.7 .8 .9 1</background><sky/></scene>
<light name="sun" type="directional"><cast_shadows>true</cast_shadows><pose>0 0 50 0 0 0</pose><diffuse>.95 .93 .88 1</diffuse><specular>.2 .2 .2 1</specular><direction>-.45 .3 -.85</direction></light>
{body}</world></sdf>'''
GROUND = ('<model name="ground"><static>true</static><link name="link"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry></collision>'
          '<visual name="v"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry><material><ambient>.5 .53 .5 1</ambient><diffuse>.5 .53 .5 1</diffuse></material></visual></link></model>')


def say(x):
    print('>> ' + x, flush=True)


def stop(x):
    print('!! ' + x, flush=True)
    sys.exit(1)


def fuel_url(link):
    """Links from the address bar of app.gazebosim.org also work."""
    u = urllib.parse.urlparse(link.strip())
    parts = [urllib.parse.unquote(p) for p in u.path.split('/') if p]
    if u.hostname == 'app.gazebosim.org' and len(parts) >= 4 and parts[1] == 'fuel':
        owner, kind, name = parts[0], parts[2], parts[3]
    elif u.hostname in ('fuel.gazebosim.org', 'fuel.ignitionrobotics.org') and len(parts) >= 4:
        owner, kind, name = parts[1:4]
    else:
        stop('The link has to come from app.gazebosim.org (the page of a world or a model).')
    if kind not in ('worlds', 'models'):
        stop('This link is not a world or a model.')
    if any('/' in p or '\\' in p or p.startswith('.') for p in (owner, name)):
        stop('The name in the link is not valid.')
    return f"https://fuel.gazebosim.org/1.0/{owner}/{kind}/{urllib.parse.quote(name)}", kind, os.path.expanduser(f'~/.gz/fuel/fuel.gazebosim.org/{owner.lower()}/{kind}/{name.lower()}')


def fetch(url):
    # Gazebo names the folder after the link as given: with %20 in it nothing would find the files later
    r = subprocess.run(['gz', 'fuel', 'download', '-u', urllib.parse.unquote(url), '-j', '4'], stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=1500)
    return r.stdout + r.stderr


def newest(d):
    v = [p for p in glob.glob(glob.escape(d) + '/*/') if os.path.basename(p[:-1]).isdigit()]
    return max(v, key=lambda p: int(os.path.basename(p[:-1])))[:-1] if v else None


def fetch_models(files, iw):
    """Every Fuel model that the files use, and what those use."""
    seen, todo = set(), set()
    scan = lambda f: {m.split('/files/')[0].strip() for m in re.findall(r'https?://fuel\.[\w.]+/1\.0/[^<"]+?/models/[^<"]+', open(f, encoding='utf-8', errors='ignore').read())}
    for f in files:
        todo |= scan(f)
    with ThreadPoolExecutor(5) as ex:
        while todo - seen:
            now = [u for u in todo - seen]
            seen |= set(now)
            miss = [u for u in now if not iw.fuel_dir(u)]
            for i, _ in enumerate(ex.map(fetch, miss), 1):
                say(f'Downloading model {i} of {len(miss)}')
            for u in now:
                d = iw.fuel_dir(u)
                for f in glob.glob(glob.escape(d) + '/*.sdf') if d else []:
                    todo |= scan(f)


def from_mesh(path, home, key, opt):
    """A 3D file becomes one solid piece of scenery with z up, standing on z = 0 around the origin."""
    import trimesh
    say('Reading the 3D model')
    try:
        sc = trimesh.load(path, force='scene')
    except Exception as e:
        stop(f'Cannot read {os.path.basename(path)}: {str(e)[:160]}')
    parts = [g for g in sc.dump() if hasattr(g, 'faces') and len(g.faces)]
    if not parts:
        stop('There are no surfaces in this file.')
    size = lambda: np.ptp(np.array([p.bounds for p in parts]).reshape(-1, 3), axis=0)
    ext, up = size(), opt.get('up', 'auto')
    if up == 'auto':
        up = 'y' if path.lower().endswith(('.glb', '.gltf')) or ext[1] < .6 * min(ext[0], ext[2]) else 'z'
    scale = float(opt.get('scale') or 0)
    if not math.isfinite(scale) or scale <= 0:
        big = float(ext.max())
        scale = next((k for k in (1, .1, .01, .001) if big * k <= 400), .001) if big > 1500 else 1.0
    M = np.eye(4) * scale
    M[3, 3] = 1
    if up == 'y':
        M = M @ np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    for p in parts:
        p.apply_transform(M)
    B = np.array([p.bounds for p in parts])
    lo, hi = B[:, 0].min(0), B[:, 1].max(0)
    if (hi - lo).max() < 2:
        stop(f'The model is only {(hi - lo).max():.2f} m wide. Import it again with a larger scale.')
    for p in parts:
        p.apply_translation([-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2]])
    say(f'It measures {hi[0] - lo[0]:.0f} x {hi[1] - lo[1]:.0f} x {hi[2] - lo[2]:.0f} m')
    d = f'{home}/{key}_scenery'
    os.makedirs(d, exist_ok=True)
    trimesh.Scene(parts).export(f'{d}/look.obj')
    solid = trimesh.util.concatenate([trimesh.Trimesh(p.vertices, p.faces, process=False) for p in parts])
    if len(solid.faces) > 300_000:
        import fast_simplification
        solid.merge_vertices()
        v, f = fast_simplification.simplify(solid.vertices.astype('float32'), solid.faces.astype('int32'), target_reduction=1 - 300_000 / len(solid.faces))
        solid = trimesh.Trimesh(v, f, process=False)
    solid.export(f'{d}/solid.stl')
    geo = lambda f: f'<geometry><mesh><uri>{f}</uri></mesh></geometry>'
    open(f'{d}/model.sdf', 'w').write(f'<?xml version="1.0"?><sdf version="1.9"><model name="scenery"><static>true</static><link name="link"><collision name="c">{geo("solid.stl")}</collision>'
                                      f'<visual name="v">{geo("look.obj")}</visual></link></model></sdf>')
    open(f'{d}/model.config', 'w').write(f'<?xml version="1.0"?><model><name>{key}_scenery</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>')
    ground = opt.get('ground', 'auto')
    if ground == 'auto':  # only when the model has no floor of its own
        up_side = (solid.face_normals[:, 2] > .7) & (solid.triangles_center[:, 2] < max(.2 * (hi - lo)[2], 1))
        ground = '0' if solid.area_faces[up_side].sum() > .5 * (hi - lo)[0] * (hi - lo)[1] else '1'
    body = f'<include><uri>model://{key}_scenery</uri></include>' + (GROUND if ground == '1' else '')
    return shell(home, key, body)


def shell(home, key, body):
    f = f'{home}/{key}.world.sdf'
    open(f, 'w').write(SHELL.format(key=key, body=body))
    return f


def absolute(path):
    """Paths next to the world file would be lost when the world moves."""
    text, base = open(path, encoding='utf-8', errors='ignore').read(), os.path.dirname(path)

    def fix(m):
        p = m[2].strip()
        full = os.path.normpath(os.path.join(base, p))
        return f'{m[1]}file://{full}{m[3]}' if '://' not in p and os.path.isfile(full) else m[0]
    new = re.sub(r'(<(?:uri|albedo_map|normal_map|roughness_map|metalness_map|diffuse|normal)>)([^<]+)(</)', fix, text)
    if new != text:
        open(path, 'w', encoding='utf-8').write(new)


def survey(key, name):
    """Distance grid, flying area and a place to take off."""
    import meshmap
    import worldlib as wl
    from map_worlds import flat_spots
    from scipy import ndimage
    sdf = f'{ROOT}/worlds/{key}.sdf'
    pts, missing = meshmap.cloud(sdf, .3)
    if len(pts) < 50:
        stop('Nothing in this map is solid (there are no collisions), so the drone would fall through it.')
    solid_xy = pts[pts[:, 2] > np.percentile(pts[:, 2], 2) + .3] if len(pts) > 200 else pts
    about = solid_xy if len(solid_xy) > 200 else pts
    a, b = np.percentile(about[:, :2], [.5, 99.5], axis=0)
    mid = np.clip([0, 0], a, b) if (b - a).max() > 2 * REACH else (a + b) / 2
    a, b = np.maximum(a - 6, mid - REACH), np.minimum(b + 6, mid + REACH)
    span = float((b - a).max())
    res = .2 if span < 32 else .25 if span < 60 else .4
    pts, _ = meshmap.cloud(sdf, min(.15, res * .5))
    pts = pts[((pts[:, :2] > a - 2) & (pts[:, :2] < b + 2)).all(1)]
    zlo, zhi = float(np.percentile(pts[:, 2], .05)) - 1, float(pts[:, 2].max()) + 8
    zhi = min(zhi, zlo + 90)
    lo = np.array([*a, zlo])
    shape = np.ceil((np.array([*b, zhi]) - lo) / res).astype(int) + 1
    i = np.round((pts - lo) / res).astype(int)
    solid = np.zeros(shape, bool)
    solid[tuple(i[((i >= 0) & (i < shape)).all(1)].T)] = True
    d = np.minimum(ndimage.distance_transform_edt(~solid).astype('float32') * res, 5.0)
    grid = wl.MeshGrid(lo, res, d)
    say('Looking for a place to take off')
    best = None
    for cx, cy in [(0, 0), tuple(mid)] + [(mid[0] + r * math.cos(t), mid[1] + r * math.sin(t)) for r in (15, 30, 50) for t in np.arange(0, 6.2, .8)]:
        if best or not (a[0] < cx < b[0] and a[1] < cy < b[1]):
            continue
        col = pts[(abs(pts[:, 0] - cx) < 10) & (abs(pts[:, 1] - cy) < 10), 2]
        for z in np.unique(np.percentile(col, [3, 15, 35, 60]).round(1)) if len(col) else []:
            for x, y, g in flat_spots(pts, cx, cy, z):
                room = [grid.d[grid.idx((x, y, g + h))] for h in (1.0, 1.4, 1.8)]
                if a[0] + 1.5 < x < b[0] - 1.5 and a[1] + 1.5 < y < b[1] - 1.5 and min(room) > .7:
                    best = x, y, g
                    break
            if best:
                break
    if not best:
        stop('There is no flat and open place for the drone in this map.')
    x, y, g = best
    column = solid[grid.idx((x, y, g + 1.5))[0], grid.idx((x, y, g + 1.5))[1], grid.idx((x, y, g + 1.5))[2]:]
    roof = bool(column.any())
    r = lambda v: [round(float(q), 2) for q in v]
    top = r((x, y, g + 1.6))
    info = {'world': key, 'about': name, 'frame': 'Gazebo ENU, metres', 'start': r((x, y, g + .1)) + [0.0], 'goal': top, 'bounds': [r(lo), r((*b, zhi))],
            'route': [r((x, y, g)), top], 'route_length': 1.6, 'route_clearance': 0, 'grid': f'{key}.npz', 'obstacles': [], 'localization': 'truth' if roof else 'gps',
            'speed': 1.5 if roof else 2.5, 'view': r((x - 9, y - 9, g + (3 if roof else 7), x, y, g + 1))}
    np.savez_compressed(f'{ROOT}/truth/{key}.npz', lo=lo, res=res, d=(d * 50).astype('uint8'), near=np.zeros((0, 3), 'float32'))
    json.dump(info, open(f'{ROOT}/truth/{key}.json', 'w'), separators=(',', ':'))
    return missing


def main():
    key, name, source, opt = sys.argv[1], sys.argv[2], sys.argv[3], json.loads(sys.argv[4])
    home = f'{ROOT}/imported/{key}'
    os.makedirs(home, exist_ok=True)
    link = source.startswith('http')
    src = None
    if link:
        url, kind, cache = fuel_url(source)
        say('Downloading from Gazebo Fuel')
        log = fetch(url) if not newest(cache) else ''
        d = newest(cache)
        if not d:
            stop('The download failed: ' + (log.strip().splitlines() or ['reason unknown'])[-1][:200])
        if kind == 'worlds':
            src = next(iter(glob.glob(glob.escape(d) + '/*.sdf') + glob.glob(glob.escape(d) + '/*.world')), None)
        else:
            src = shell(home, key, f'<include><uri>{url}</uri></include>' + GROUND)
    else:
        for f in os.listdir(source):
            if f != '.upload':
                shutil.move(f'{source}/{f}', f'{home}/{f}')
    import import_worlds as iw  # after the files are in place: it looks for model folders
    if not link:
        files = sorted((p for p in glob.glob(f'{home}/**/*', recursive=True) if os.path.isfile(p) and '__MACOSX' not in p), key=lambda p: (p.count('/'), p))
        is_world = lambda p: '<world' in open(p, encoding='utf-8', errors='ignore').read(200_000)
        src = next((p for p in files if p.lower().endswith(('.world', '.sdf')) and is_world(p)), None)
        if src:
            absolute(src)
        elif any(p.endswith('/model.sdf') for p in files):
            m = os.path.dirname(next(p for p in files if p.endswith('/model.sdf')))
            if m == home:  # the model lies directly in the package
                m = f'{home}/{key}_model'
                os.makedirs(m)
                for f in os.listdir(home):
                    if f != f'{key}_model':
                        shutil.move(f'{home}/{f}', f'{m}/{f}')
            if not os.path.exists(f'{m}/model.config'):
                open(f'{m}/model.config', 'w').write(f'<?xml version="1.0"?><model><name>{key}</name><sdf version="1.9">model.sdf</sdf></model>')
            src = shell(home, key, f'<include><uri>model://{os.path.basename(m)}</uri></include>' + GROUND)
        else:
            mesh = next((p for p in files if p.lower().endswith(MESHES)), None)
            if not mesh:
                stop('There is no map in this file. It needs a .world or .sdf file, a Gazebo model folder, or a model: ' + ', '.join(MESHES) + '.')
            src = from_mesh(mesh, home, key, opt)
        os.execv(sys.executable, [sys.executable, __file__, key, name, 'ready:' + src, sys.argv[4]]) if not source.startswith('ready:') else None
    finish(key, name, src, iw)


def finish(key, name, src, iw):
    fetch_models([src] + glob.glob(f'{ROOT}/imported/{key}/**/*.sdf', recursive=True), iw)
    say('Preparing the map for PX4')
    iw.WORLDS[key] = src
    iw.convert(key)
    say('Measuring the distances to obstacles')
    missing = survey(key, name)
    say('Building the 3D view')
    import preview
    preview.make(key)
    say('Trying it in Gazebo')
    env = dict(os.environ, GZ_PARTITION=f'import_{os.getpid()}', GZ_SIM_RESOURCE_PATH=iw.RESOURCES)
    for k in ('LD_LIBRARY_PATH', 'PYTHONPATH', 'GZ_CONFIG_PATH'):
        env.pop(k, None)
    r = subprocess.run(['/usr/bin/gz', 'sim', '-s', '-r', '--iterations', '5', f'{ROOT}/worlds/{key}.sdf'], env=env, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=300)
    bad = [x for x in (r.stdout + r.stderr).splitlines() if 'Error Code' in x or 'Failed to load a world' in x]
    print('\n'.join(bad[:10]), flush=True)
    if r.returncode or any('Failed to load a world' in x for x in bad):
        stop('Gazebo cannot open this map. ' + (bad or [''])[0][:200])
    import library as lib
    mine = lib.read(f'{HERE}/data/worlds.json', {})
    info = lib.read(f'{ROOT}/truth/{key}.json')
    (x0, y0, _), (x1, y1, _) = info['bounds']
    mine[key] = {'name': name, 'about': f'Imported {__import__("time").strftime("%Y-%m-%d")}, {x1 - x0:.0f} x {y1 - y0:.0f} m' + (f', {len(set(missing))} models missing' if missing else '')}
    lib.write(f'{HERE}/data/worlds.json', mine)
    say('Done')


def undo(key):
    for f in (f'{ROOT}/truth/{key}.json', f'{ROOT}/truth/{key}.npz', f'{ROOT}/worlds/{key}.sdf', f'{HERE}/data/{key}.mesh', os.path.expanduser(f'~/PX4-Autopilot/Tools/simulation/gz/worlds/{key}.sdf')):
        if os.path.lexists(f):
            os.unlink(f)
    shutil.rmtree(f'{ROOT}/imported/{key}', ignore_errors=True)


if __name__ == '__main__':
    try:
        if sys.argv[3].startswith('ready:'):  # second start, so that every module sees the new model folders
            import import_worlds
            finish(sys.argv[1], sys.argv[2], sys.argv[3][6:], import_worlds)
        else:
            main()
    except SystemExit as e:
        if e.code:
            undo(sys.argv[1])
        raise
    except Exception as e:
        import traceback
        traceback.print_exc()
        print(f'!! {type(e).__name__}: {str(e)[:200]}', flush=True)
        undo(sys.argv[1])
        sys.exit(1)
