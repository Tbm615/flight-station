#!/usr/bin/env python3
"""Turn realistic open-source Gazebo worlds into worlds that PX4 can fly in.

Keeps the scenery, lights and materials. Replaces physics, magnetic field and GPS origin
with the values PX4 expects, and drops plugins, robots and GUI settings of the original project.
"""
import copy, glob, os, re, sys
import xml.etree.ElementTree as ET

HOME = os.path.expanduser('~')
SRC, FUEL = f'{HOME}/world_src', f'{HOME}/.gz/fuel/fuel.gazebosim.org/openrobotics/worlds'
HERE = os.path.dirname(os.path.abspath(__file__))
PX4_WORLDS = f'{HOME}/PX4-Autopilot/Tools/simulation/gz/worlds'
CP = f'{SRC}/clearpath/clearpath_gz'
WORLDS = {
    'lake_house': f'{FUEL}/harmonic world/3/harmonic.sdf',
    'factory_hall': f'{FUEL}/edifice demo/4/edifice.sdf',
    'warehouse_hall': f'{FUEL}/industrial-warehouse/4/industrial-warehouse.sdf',
    'small_house': f'{SRC}/house/worlds/small_house.world',
    'cave_darpa': f'{FUEL}/cave circuit 08/1/cave_circuit_08.sdf',
    'subway_darpa': f'{FUEL}/urban circuit 02/1/urban_circuit_02.sdf',
    'finals_darpa': f'{FUEL}/finals prize round world 07/1/final_event_07.sdf',
    'river_pipeline': f'{CP}/worlds/pipeline.sdf',
    'solar_farm': f'{CP}/worlds/solar_farm.sdf',
    'construction_site': f'{CP}/worlds/construction.sdf',
}
# Models that only have a picture: these visual parts also become solid ('*' = all of them).
SOLID = {'harmonic terrain objects': ('JeffreyTreeBark', 'JeffreyTreeLeaves', 'Log', 'Stump'), 'depot': '*'}
# The underground worlds are almost black: robots carry lamps there. This adds soft light.
LAMPS = ('cave_darpa', 'subway_darpa', 'finals_darpa')
MODELS = f'{HERE}/models'  # cleaned copies of the Fuel models; meshes stay links into the Fuel cache
# Folders with models of the worlds that the user imported in the app.
OWN = sorted({os.path.dirname(os.path.dirname(p)) for k in range(5) for p in glob.glob(f'{HERE}/imported/*/' + '*/' * k + 'model.config')} | {p[:-1] for p in glob.glob(f'{HERE}/imported/*/')})
RESOURCES = ':'.join([MODELS, f'{CP}/meshes', f'{SRC}/house/models', f'{SRC}/house', SRC, *OWN])
DROP = {'plugin', 'gui', 'physics', 'magnetic_field', 'spherical_coordinates', 'gravity', 'atmosphere', 'wind', 'audio', 'state', 'actor'}
PX4 = '''<w><physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor><real_time_update_rate>250</real_time_update_rate></physics>
<gravity>0 0 -9.8</gravity><magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field><atmosphere type="adiabatic"/>
<spherical_coordinates><surface_model>EARTH_WGS84</surface_model><world_frame_orientation>ENU</world_frame_orientation><latitude_deg>47.397971057728974</latitude_deg>
<longitude_deg>8.546163739800146</longitude_deg><elevation>0</elevation></spherical_coordinates></w>'''


def read_xml(path):
    text = open(path, encoding='utf-8', errors='ignore').read().lstrip('\ufeff \t\r\n')
    text = re.sub(r'<(/?)(\w+):(\w+)', r'<\1\2_\3', text)  # undeclared prefixes
    return ET.fromstring(re.sub(r'(\s)(\w+):(\w+)=', r'\1\2_\3=', text).encode())


def fuel_dir(uri):
    m = re.match(r'https?://fuel\.[\w.]+/1\.0/([^/]+)/models/([^/]+)', uri.strip())
    if not m:
        return None
    rel = f"{m[1].lower()}/models/{m[2].replace('%20', ' ').lower()}"
    found = [p for h in ('fuel.gazebosim.org', 'fuel.ignitionrobotics.org') for p in glob.glob(glob.escape(f'{HOME}/.gz/fuel/{h}/{rel}') + '/*/')
             if os.path.basename(p[:-1]).isdigit()]
    return max(found, key=lambda p: int(os.path.basename(p[:-1])))[:-1] if found else None


def own_model(uri):
    name = uri.replace('model://', '').strip('/')
    return next((f'{r}/{name}' for r in OWN if os.path.exists(f'{r}/{name}/model.config')), None)


def clean(root):
    """Remove what new Gazebo versions reject or what belongs to the original project."""
    for m in list(root.iter()):
        for el in list(m):
            if (el.tag == 'plugin' and 'ShaderParam' not in el.get('name', '')) or el.tag == 'inertial' or (el.tag == 'script' and m.tag == 'material'):
                m.remove(el)
            elif el.tag in ('uri', 'albedo_map') and not (el.text or '').strip():
                m.remove(el)
            elif el.tag == 'uri':
                el.text = el.text.strip()
    for m in list(root.iter()):  # an include that is not a link or a path cannot be loaded
        for el in m.findall('include'):
            uri = el.findtext('uri') or ''
            if '://' not in uri and not own_model(uri):
                m.remove(el)
    for m in root.iter():  # scenery only: nothing has to fall over or be simulated
        if m.tag in ('model', 'include'):
            st = m.find('static')
            if st is None:
                st = ET.SubElement(m, 'static')
            st.text = 'true'
    for inc in root.iter('include'):
        uri = inc.findtext('uri')
        house = f"{SRC}/house/models/{uri[8:]}" if uri.startswith('model://') else ''
        d = fuel_dir(uri) or (house if os.path.isdir(house) else None) or own_model(uri)
        if d:
            inc.find('uri').text = 'model://' + local_model(d)


def local_model(d):
    fuel = os.path.basename(d).isdigit()
    own = re.match(re.escape(f'{HERE}/imported/') + r'(\w+)/', d + '/')
    name = ('fuel_' if fuel else f'own_{own[1]}_' if own else 'house_') + re.sub(r'\W+', '_', os.path.basename(os.path.dirname(d) if fuel else d))
    out = f'{MODELS}/{name}'
    if name in DONE:
        return name
    DONE.add(name)
    os.makedirs(out, exist_ok=True)
    for f in os.listdir(d):
        if f.endswith('.sdf'):
            root = read_xml(f'{d}/{f}')
            clean(root)
            solid_terrain(root, d, out)
            make_solid(root, SOLID.get(os.path.basename(os.path.dirname(d)), ()), d, out)
            ET.ElementTree(root).write(f'{out}/{f}', encoding='utf-8', xml_declaration=True)
        elif f == 'model.config':
            root = read_xml(f'{d}/{f}')
            ET.ElementTree(root).write(f'{out}/{f}', encoding='utf-8', xml_declaration=True)
        elif not os.path.lexists(f'{out}/{f}'):
            os.symlink(f'{d}/{f}', f'{out}/{f}')
    return name


def make_solid(root, parts, src, out):
    """Gazebo ignores <submesh> in a collision and takes the whole file, so write the parts to one mesh."""
    if not parts:
        return
    import numpy as np
    import trimesh
    import meshmap as mm
    for n, link in enumerate(root.iter('link')):
        V, F, k = [], [], 0
        for v in link.findall('visual'):
            mesh = v.find('geometry/mesh')
            sub = mesh.findtext('submesh/name') if mesh is not None else None
            if mesh is None or (parts != '*' and sub not in parts):
                continue
            v0, f0 = mm.load_mesh(mm.resolve(mesh.findtext('uri'), src), sub)
            if (mesh.findtext('submesh/center') or '').strip() in ('1', 'true'):
                v0 = v0 - (v0.min(0) + v0.max(0)) / 2
            M = mm.mat(v.find('pose'))
            V.append((v0 * [float(x) for x in (mesh.findtext('scale') or '1 1 1').split()]) @ M[:3, :3].T + M[:3, 3])
            F.append(f0 + k)
            k += len(v0)
        if V:
            trimesh.Trimesh(np.vstack(V), np.vstack(F), process=False).export(f'{out}/solid_{n}.stl')
            c = ET.SubElement(link, 'collision', name=f'solid_{n}')
            ET.SubElement(ET.SubElement(ET.SubElement(c, 'geometry'), 'mesh'), 'uri').text = f'solid_{n}.stl'


def solid_terrain(root, src, out, reach=160):
    """Bodies hang in the air above a Gazebo heightmap collision, so make a normal mesh of the same terrain."""
    for c in [c for c in root.iter('collision') if c.find('geometry/heightmap') is not None]:
        import numpy as np
        import trimesh
        import meshmap as mm
        h, M = c.find('geometry/heightmap'), mm.mat(c.find('pose'))
        X, Y, Z = mm.terrain(h, src, M)
        i, j = np.flatnonzero(abs(X) < reach), np.flatnonzero(abs(Y) < reach)
        x, y = np.meshgrid(X[i], Y[j])
        n = np.arange(x.size).reshape(x.shape)
        a, b, p, q = n[:-1, :-1].ravel(), n[:-1, 1:].ravel(), n[1:, :-1].ravel(), n[1:, 1:].ravel()
        V = np.stack([x.ravel(), y.ravel(), Z[np.ix_(j, i)].ravel()], 1)
        trimesh.Trimesh(V, np.vstack([np.stack([a, b, q], 1), np.stack([a, q, p], 1)]), process=False).export(f'{out}/terrain.stl')
        for e in list(c):
            c.remove(e)
        ET.SubElement(ET.SubElement(ET.SubElement(c, 'geometry'), 'mesh'), 'uri').text = 'terrain.stl'


def lamps(world, scene):
    for t in scene.findall('ambient'):
        scene.remove(t)
    ET.SubElement(scene, 'ambient').text = '0.75 0.75 0.78 1'
    for i, way in enumerate(('0.4 0.3 -0.9', '-0.6 -0.5 -0.4', '0.5 -0.7 0.3')):
        world.append(ET.fromstring(f'<light name="soft_{i}" type="directional"><cast_shadows>false</cast_shadows><diffuse>.42 .42 .44 1</diffuse>'
                                   f'<specular>.02 .02 .02 1</specular><direction>{way}</direction></light>'))


DONE = set()


def convert(name):
    src = WORLDS[name]
    root = read_xml(src)
    world = root.find('world')
    dropped = {}
    for el in list(world):
        if el.tag in DROP:
            world.remove(el)
            dropped[el.tag] = dropped.get(el.tag, 0) + 1
    clean(world)
    world.set('name', name)
    for i, el in enumerate(ET.fromstring(PX4)):
        world.insert(i, el)
    scene = world.find('scene')
    if scene is None:
        scene = ET.SubElement(world, 'scene')
    for t in ('grid', 'origin_visual'):
        e = scene.find(t)
        if e is None:
            e = ET.SubElement(scene, t)
        e.text = 'false'
    if name in LAMPS:
        lamps(world, scene)
    out = f'{HERE}/worlds/{name}.sdf'
    os.makedirs(os.path.dirname(out), exist_ok=True)
    ET.ElementTree(root).write(out, encoding='utf-8', xml_declaration=True)
    link = f'{PX4_WORLDS}/{name}.sdf'
    if os.path.isdir(PX4_WORLDS) and not os.path.lexists(link):
        os.symlink(out, link)
    n = lambda t: len(world.findall(t))
    print(f"{name:18s} includes {n('include'):3d} models {n('model'):3d} lights {n('light'):2d} sky {scene.find('sky') is not None} dropped {dropped}")


if __name__ == '__main__':
    if sys.argv[1:] == ['--resources']:
        print(RESOURCES)
    else:
        for w in sys.argv[1:] or WORLDS:
            convert(w)
