#!/usr/bin/env python3
"""Makes more drones for PX4 out of models of Gazebo Fuel (mostly the DARPA SubT challenge): make_drones.py [NAME ...]

The bodies, weights and propeller positions are those of the originals. Motors and controller settings are derived from the
X500, which PX4 is tuned for: every drone gets the same thrust reserve, and its rate gains follow from its arm length."""
import glob
import io
import json
import math
import os
import re
import shutil
import subprocess
import sys
import urllib.parse

import fast_simplification
import numpy as np
import sdformat14 as sdformat
import trimesh

HOME = os.path.expanduser('~')
ROOT = os.path.dirname(os.path.abspath(__file__))
MODELS = f'{HOME}/PX4-Autopilot/Tools/simulation/gz/models'
FUEL = f'{HOME}/.gz/fuel/fuel.gazebosim.org'
OR = 'OpenRobotics'
# key: owner, model on Fuel, name, description, group, sensors
DRONES = {
    'hexa_x4': (OR, 'X4 UAV Config 1', 'X4 hexacopter', 'Six rotors, 3.5 kg. Steady, with room for sensors.', 'Hexacopters', ['camera', 'lidar3d']),
    'typhoon_h480': ('gambit', 'Typhoon H480', 'Typhoon H480', 'Six rotors, 2.7 kg, a camera drone with landing legs.', 'Hexacopters', ['camera', 'depth']),
    'hovermap': (OR, 'EMESENT_HOVERMAP_SENSOR_CONFIG_1', 'Emesent Hovermap', 'The heaviest one: 5.4 kg with 15 inch propellers. Made for mapping mines.', 'Large quadcopters', ['camera', 'lidar3d']),
    'matrice_100': (OR, 'CERBERUS_M100_SENSOR_CONFIG_1', 'Matrice 100', '3.8 kg. Team Cerberus explored caves with it.', 'Large quadcopters', ['camera', 'lidar3d']),
    'pam': (OR, 'CORO_PAM_SENSOR_CONFIG_1', 'CoRo Pam', '3.6 kg, a plain box between long arms.', 'Large quadcopters', ['camera', 'depth']),
    'shafter': (OR, 'COSTAR_SHAFTER_SENSOR_CONFIG_1', 'CoSTAR Shafter', '3.1 kg, built by the team of NASA JPL for tunnels.', 'Large quadcopters', ['camera', 'lidar3d']),
    'gagarin': (OR, 'CERBERUS_GAGARIN_SENSOR_CONFIG_1', 'Gagarin', '2.3 kg inside a cage that survives collisions.', 'Medium quadcopters', ['camera', 'lidar3d']),
    'qav500': (OR, 'MARBLE_QAV500_SENSOR_CONFIG_1', 'QAV500', '2.1 kg, wide carbon frame of team Marble.', 'Medium quadcopters', ['depth', 'camera']),
    'iris': (OR, 'Iris with Standoffs', 'Iris', '1.9 kg. The classic drone of PX4 and ArduPilot simulations.', 'Medium quadcopters', ['camera']),
    'ds1': (OR, 'EXPLORER_DS1_SENSOR_CONFIG_1', 'Explorer DS1', '1.6 kg, slim, scans all around.', 'Medium quadcopters', ['depth', 'lidar3d']),
    'crystal': (OR, 'CORO_CRYSTAL_SENSOR_CONFIG_1', 'CoRo Crystal', '1.5 kg and compact, for narrow rooms.', 'Small quadcopters', ['depth']),
    'x3': (OR, 'X3 UAV Config 1', 'X3', '1.5 kg, the standard quadcopter of the SubT challenge.', 'Small quadcopters', ['camera', 'lidar2d']),
    'rmf': (OR, 'CERBERUS_RMF_SENSOR_CONFIG_1', 'RMF-Owl', 'The smallest: 0.5 kg, hardly 40 cm wide. Fits through any gap.', 'Small quadcopters', ['camera']),
}
X500 = {'mass': 2.06, 'arm': .246, 'spin': 768.6}  # weight, centre to motor, motor speed while hovering


def fetch(owner, name):
    """Folder of the newest downloaded version; downloads it when needed."""
    find = lambda: sorted(glob.glob(f'{FUEL}/{owner.lower()}/models/{glob.escape(name.lower())}/*/model.sdf'), key=lambda p: int(p.split('/')[-2]))
    if not find():
        url = f'https://fuel.gazebosim.org/1.0/{owner}/models/{urllib.parse.quote(name)}'
        subprocess.run(['gz', 'fuel', 'download', '-u', url], check=True, stdout=subprocess.DEVNULL)
    return os.path.dirname(find()[-1])


def pose(p):
    q, m = p.rot(), np.eye(4)
    m[:3, :3] = trimesh.transformations.quaternion_matrix([q.w(), q.x(), q.y(), q.z()])[:3, :3]
    m[:3, 3] = p.pos().x(), p.pos().y(), p.pos().z()
    return m


def shape(g, folder):
    """Geometry of a visual as [(mesh, colour or None)]; the colours are those of the file."""
    kind = str(g.type()).split('.')[-1]
    if kind == 'BOX':
        s = g.box_shape().size()
        return [(trimesh.creation.box((s.x(), s.y(), s.z())), None)]
    if kind == 'CYLINDER':
        return [(trimesh.creation.cylinder(g.cylinder_shape().radius(), g.cylinder_shape().length(), sections=20), None)]
    if kind == 'SPHERE':
        return [(trimesh.creation.icosphere(2, g.sphere_shape().radius()), None)]
    if kind != 'MESH':
        return []
    s = g.mesh_shape()
    name = urllib.parse.unquote(s.uri().split('/')[-1])
    f = next(iter(glob.glob(f'{glob.escape(folder)}/**/{glob.escape(name)}', recursive=True)), None)
    if not f:
        print('   missing', name)
        return []
    (scene, unit), out = load(f), []
    for node in scene.graph.nodes_geometry:
        T, k = scene.graph[node]
        m = scene.geometry[k]
        if not isinstance(m, trimesh.Trimesh) or not len(m.faces):
            continue
        m, c = m.copy(), None
        mat = getattr(m.visual, 'material', None)
        if mat is not None:
            c = getattr(mat, 'main_color', None)
            pic = getattr(mat, 'image', None)
            if pic is not None:
                c = np.array(pic.convert('RGB').resize((1, 1)).getpixel((0, 0)))
        m.apply_transform(T)
        m.apply_scale((s.scale().x() * unit, s.scale().y() * unit, s.scale().z() * unit))
        out.append((m, None if c is None else np.asarray(c[:3], float) / 255))
    return out


def unit_colour(m):
    v = [float(x) for x in m[2].split()]
    return f"<{m[1]}>{' '.join(f'{x / 255 if max(v[:3]) > 1 else x:.3f}' for x in v[:3])} 1</"


GAZEBO = {'Black': .05, 'DarkGrey': .16, 'Grey': .5, 'LightGrey': .7, 'White': .92, 'Blue': (.1, .2, .8), 'Red': (.8, .1, .1), 'Orange': (.95, .5, .1), 'Yellow': (.9, .8, .1), 'Green': (.1, .6, .2)}


def named_colour(m):
    """Materials that only name a colour of the old Gazebo."""
    c = GAZEBO.get((re.search(r'<name>\s*Gazebo/(\w+)', m[0]) or [0, ''])[1])
    return m[0] if c is None else '<material><diffuse>%s 1</diffuse></material>' % ' '.join(map(str, c if isinstance(c, tuple) else (c,) * 3))


def load(f):
    text, k = open(f, encoding='utf-8', errors='ignore').read() if f.lower().endswith('.dae') else '', 1.0
    try:
        sc = trimesh.load(f, force='scene')
    except Exception:  # names with < in them
        text = re.sub(r'"[^"\n]*"', lambda m: m[0].replace('<', '_').replace('>', '_'), text)
        sc = trimesh.load(io.BytesIO(text.encode()), file_type='dae', force='scene')
    unit = re.search(r'<unit[^>]*meter="([\d.eE+-]+)"', text[:6000])
    if unit and getattr(sc, 'units', None) != 'applied':
        k = float(unit[1])
    return sc, k


def light(m, most):
    if len(m.faces) <= most:
        return m
    m.merge_vertices(merge_tex=True, merge_norm=True)
    if len(m.faces) <= most:
        return m
    v, f = m.vertices.astype(np.float32), m.faces.astype(np.int32)
    for hard in (5, 9):  # models of many loose parts need a second, rougher pass
        if len(f) > most * 1.3:
            v, f = fast_simplification.simplify(v, f, 1 - most / len(f), agg=hard)
    grid = .002
    while len(f) > most * 1.3 and grid < .02:  # still too many: join all corners that are this close to each other
        q, back = np.unique((v / grid).round().astype(np.int64), axis=0, return_inverse=True)
        g = back.reshape(-1)[f]
        g = g[(g[:, 0] != g[:, 1]) & (g[:, 1] != g[:, 2]) & (g[:, 0] != g[:, 2])]
        g = g[np.unique(np.sort(g, axis=1), axis=0, return_index=True)[1]]
        if len(g) <= most * 1.3:
            v, f = (q * grid).astype(np.float32), g
        grid *= 1.35
    return trimesh.Trimesh(v, f, process=False)


def write_mesh(parts, path, most, small=8000):
    """Puts parts of the same colour together. Returns [(file, colour)]."""
    groups, out = {}, []
    for m, c in parts:
        groups.setdefault(tuple(np.round(c, 1)) if c is not None else (.3, .3, .3), []).append((m, c))
    total = sum(len(m.faces) for m, _ in parts)
    share = lambda m: light(trimesh.Trimesh(m.vertices, m.faces, process=False), max(int(most * len(m.faces) / total), small))  # part by part: thin legs must not vanish beside a dense body
    for i, l in enumerate(sorted(groups.values(), key=lambda l: -sum(len(m.faces) for m, _ in l))):
        m = trimesh.util.concatenate([share(m) for m, _ in l])
        m.export(f'{path}_{i}.stl')
        out.append((f'{os.path.basename(path)}_{i}.stl', l[0][1] if l[0][1] is not None else np.array([.3, .3, .3])))
    return out


def visuals(name, files, key, at='0 0 0 0 0 0'):
    c = lambda v: ' '.join(f'{x:.2f}' for x in v)
    return ''.join(f'''
      <visual name="{name}_{i}"><pose>{at}</pose><geometry><mesh><uri>model://frame_{key}/meshes/{f}</uri></mesh></geometry>
        <material><ambient>{c(k)} 1</ambient><diffuse>{c(k)} 1</diffuse><specular>.2 .2 .2 1</specular></material></visual>''' for i, (f, k) in enumerate(files))


def layers(body, most=6):
    """Boxes that wrap the body closely: one for every range of heights that is about equally wide. Returns [(centre, size, round)]."""
    m = trimesh.util.concatenate([trimesh.Trimesh(g.vertices, g.faces, process=False) for g, _ in body])
    p = trimesh.sample.sample_surface(m, 60000, seed=1)[0]
    lo, hi = np.percentile(p[:, 2], .05), np.percentile(p[:, 2], 99.9)
    edges = np.linspace(lo, hi, max(int((hi - lo) / .02), 1) + 1)
    out = []
    for a, b in zip(edges[:-1], edges[1:]):
        q = p[(p[:, 2] >= a) & (p[:, 2] <= b)]
        if len(q) > 40:
            out.append([a, b, np.percentile(q[:, :2], .5, axis=0), np.percentile(q[:, :2], 99.5, axis=0)])
        elif out:
            out[-1][1] = b
    waste = lambda u, v: sum((k[1] - k[0]) * (np.prod(np.maximum(u[3], v[3]) - np.minimum(u[2], v[2])) - np.prod(k[3] - k[2])) for k in (u, v))
    while len(out) > 1:  # join the neighbours that lose the least by it
        i = min(range(len(out) - 1), key=lambda i: waste(out[i], out[i + 1]))
        if len(out) <= most and waste(out[i], out[i + 1]) > .0002:
            break
        u, v = out[i], out.pop(i + 1)
        out[i] = [u[0], v[1], np.minimum(u[2], v[2]), np.maximum(u[3], v[3])]
    return [(np.array([*(l + h) / 2, (a + b) / 2]), np.array([*np.maximum(h - l, .01), b - a]), False) for a, b, l, h in out]


def collision(i, s):
    c, d, disc = s
    v = f'<cylinder><radius>{d[0] / 2:.3f}</radius><length>{d[2]:.3f}</length></cylinder>' if disc else f'<box><size>{d[0]:.3f} {d[1]:.3f} {d[2]:.3f}</size></box>'
    return f'''
      <collision name="{'propeller' if disc else 'body'}_{i}"><pose>{c[0]:.4f} {c[1]:.4f} {c[2]:.4f} 0 0 0</pose><geometry>{v}</geometry></collision>'''


def inertia(x, y, z):
    return f'<inertia><ixx>{x:.6g}</ixx><iyy>{y:.6g}</iyy><izz>{z:.6g}</izz></inertia>'


def make(key):
    owner, model, name, about, group, sensors = DRONES[key]
    folder = fetch(owner, model)
    text = open(f'{folder}/model.sdf', encoding='utf-8', errors='ignore').read()
    clean = re.sub(r'<!--.*?-->', '', text, flags=re.S)
    clean = re.sub(r'<material>.*?</material>', named_colour, clean, flags=re.S)
    for tag in ('sensor', 'plugin', 'light', 'include', 'particle_emitter', 'script'):  # not needed, and some of them are not valid
        clean = re.sub(rf'<{tag}\b[^>]*?(?<!/)>.*?</{tag}>', '', clean, flags=re.S)
    clean = re.sub(r'<(ambient|diffuse|specular|emissive)>([^<]*)</', unit_colour, clean)
    root = sdformat.Root()
    root.load_sdf_string(clean)
    m = root.model()
    turning = {}
    for p in re.findall(r'<plugin[^>]*MulticopterMotorModel.*?</plugin>', text, re.S):
        turning[re.search(r'<linkName>\s*(.*?)\s*<', p)[1].split('/')[-1]] = re.search(r'<turningDirection>\s*(\w+)', p)[1]
    base, body, rotors, mass = None, [], [], 0
    links = [m.link_by_index(i) for i in range(m.link_count())]
    base = next((k for k in links if k.name().split('/')[-1] == 'base_link'), links[0])
    B = np.linalg.inv(pose(base.semantic_pose().resolve('')))
    for k in links:
        T, short = B @ pose(k.semantic_pose().resolve('')), k.name().split('/')[-1]
        mass += k.inertial().mass_matrix().mass()
        parts = []
        for j in range(k.visual_count()):
            v = k.visual_by_index(j)
            c = v.material().diffuse() if v.material() else None
            c = None if c is None or (c.r(), c.g(), c.b()) == (1, 1, 1) else np.array([c.r(), c.g(), c.b()])
            for g, own in shape(v.geometry(), folder):
                g.apply_transform(pose(v.semantic_pose().resolve('')))
                parts.append((g, own if own is not None else c))
        if short in turning or re.fullmatch(r'rotor_\d|ShArm_\d_link', short):
            way = turning.get(short) or ('ccw' if 'ccw' in ' '.join(re.findall(rf'(?s)name=.{short}.*?</link>', text)[:1]).lower() else 'cw')
            rotors.append((T, way, parts))
        else:
            for g, c in parts:
                if len(g.faces) and np.ptp(g.bounds, axis=0).max() < 3:
                    g.apply_transform(T)
                    body.append((g, c))
    if len(rotors) < 4:
        raise RuntimeError(f'only {len(rotors)} rotors')
    round_ = sorted(range(len(rotors)), key=lambda i: math.atan2(rotors[i][0][1, 3], rotors[i][0][0, 3]))
    ways = [rotors[i][1] for i in round_]
    if any(a == b for a, b in zip(ways, ways[1:] + ways[:1])):  # not in turns, a mistake in the file: the drone could not hold its heading
        for k, i in enumerate(round_):
            rotors[i] = (rotors[i][0], 'cw' if k % 2 else 'ccw', rotors[i][2])
    out = f'{ROOT}/frames/{key}'
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(f'{out}/meshes')
    v = np.concatenate([g.vertices for g, _ in body])
    hub = np.array([T[:3, 3] for T, *_ in rotors])
    centre = np.array([*hub[:, :2].mean(0), 0])  # PX4 expects the weight in the middle of the propellers
    v, hub = v - centre, hub - centre
    for g, _ in body:
        g.apply_translation(-centre)
    near, arm, n = np.hypot(v[:, 0], v[:, 1]), float(np.hypot(hub[:, 0], hub[:, 1]).mean()), len(rotors)
    gap = min(np.linalg.norm(hub[i, :2] - hub[j, :2]) for i in range(n) for j in range(i))
    prop = [max((np.hypot(*(np.asarray(g.vertices) @ T[:3, :3].T)[:, :2].T).max() for g, _ in parts), default=0) for T, _, parts in rotors]
    prop = float(np.clip(np.median(prop), .05, gap * .5))
    low, high = float(v[:, 2].min()), float(v[near < .12][:, 2].max(initial=0))
    slim = v[abs(v[:, 1]) < .07]
    front = float(min(slim[:, 0].max(), arm * 1.8))
    eye = float(np.median(slim[slim[:, 0] > front - .03][:, 2]))  # sensors that look ahead sit at the tip, not below a cage
    radius = round(float(max(np.hypot(hub[:, 0], hub[:, 1]).max() + prop, np.percentile(near, 99.5))), 2)
    I, thrust = np.array([.174, .174, .32]) * mass * arm ** 2, mass * 9.81 / n / X500['spin'] ** 2
    files = write_mesh(body, f'{out}/meshes/body', 60000)
    links_, plugins, px4 = '', '', {'CA_ROTOR_COUNT': n}
    done = {}
    for i, ((T, way, parts), h) in enumerate(zip(rotors, hub)):
        blades = [(g, c if c is not None and np.mean(c) < .8 else np.array([.12, .13, .15])) for g, c in parts]
        for g, _ in blades:
            R = np.eye(4)
            R[:3, :3] = T[:3, :3]
            g.apply_transform(R)
        if not blades:
            blades = [(trimesh.creation.box((prop * 2, .025, .006)), np.array([.12, .13, .15]))]
        done[i] = write_mesh(blades, f'{out}/meshes/rotor{i}', 2500, 2500)
        links_ += f'''
    <link name="rotor_{i}">
      <pose>{h[0]:.4f} {h[1]:.4f} {h[2]:.4f} 0 0 0</pose>
      <inertial><mass>0.016</mass>{inertia(3.8465e-7, 2.61159e-5, 2.64986e-5)}</inertial>{visuals(f'rotor_{i}', done[i], key)}
    </link>
    <joint name="rotor_{i}_joint" type="revolute"><parent>base_link</parent><child>rotor_{i}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis></joint>'''
        plugins += f'''
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{i}_joint</jointName><linkName>rotor_{i}</linkName><turningDirection>{way}</turningDirection>
      <timeConstantUp>0.0125</timeConstantUp><timeConstantDown>0.025</timeConstantDown><maxRotVelocity>1000.0</maxRotVelocity>
      <motorConstant>{thrust:.6g}</motorConstant><momentConstant>{.016 * arm ** 2 / X500['arm'] ** 2:.5f}</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic><motorNumber>{i}</motorNumber>
      <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient><rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim><motorType>velocity</motorType>
    </plugin>'''
        px4 |= {f'CA_ROTOR{i}_PX': round(h[0], 3), f'CA_ROTOR{i}_PY': round(-h[1], 3), f'CA_ROTOR{i}_KM': .05 if way == 'ccw' else -.05,
                f'SIM_GZ_EC_FUNC{i + 1}': 101 + i, f'SIM_GZ_EC_MIN{i + 1}': 150, f'SIM_GZ_EC_MAX{i + 1}': 1000}
    side = lambda k: float(np.sqrt((hub[:, k] ** 2).mean()))
    k = lambda moment, lever: round(min(max(moment / (mass * lever) / .0605, .2), 5), 2)  # .0605: the same for the X500
    px4 |= {'MC_ROLLRATE_K': k(I[0], side(1)), 'MC_PITCHRATE_K': k(I[1], side(0))}
    solid = layers(body) + [(np.array([h[0], h[1], h[2]]), np.array([prop * 2, prop * 2, .012]), True) for h in hub]
    low = min(c[2] - s[2] / 2 for c, s, _ in solid)
    parts = open(f'{MODELS}/x500_base/model.sdf').read()
    instruments = ''.join('\n      ' + s for s in re.findall(r'<sensor .*?</sensor>', parts, re.S))
    with open(f'{out}/model.sdf', 'w') as f:
        f.write(f'''<?xml version="1.0"?>
<!-- Made by make_drones.py from "{model}" by {owner}, https://app.gazebosim.org -->
<sdf version="1.9">
  <model name="frame_{key}">
    <pose>0 0 {-low:.3f} 0 0 0</pose>
    <self_collide>false</self_collide>
    <link name="base_link">
      <inertial><mass>{mass - .016 * n:.4f}</mass>{inertia(*I)}</inertial>{visuals('body', files, key)}
{''.join(map(collision, range(len(solid)), solid))}{instruments}
    </link>{links_}{plugins}
  </model>
</sdf>
''')
    config(out, f'frame_{key}', model, owner)
    frame = {'key': f'frame_{key}', 'name': name, 'mass': round(mass, 3), 'radius': radius, 'low': round(float(-low), 3), 'top': round(high + .045, 3), 'bottom': round(max(-float(v[near < .06][:, 2].min(initial=-.03)), .03) + .02, 3),
             'front': round(front + .015, 3), 'eye': round(eye, 3), 'rotors': [[round(float(h[0]), 3), round(float(h[1]), 3)] for h in hub], 'prop': round(prop, 3), 'px4': px4, 'source': f'https://app.gazebosim.org/{owner}/fuel/models/{urllib.parse.quote(model)}'}
    json.dump(frame, open(f'{out}/frame.json', 'w'), indent=1)
    link = f'{MODELS}/frame_{key}'
    if os.path.islink(link) or not os.path.exists(link):
        os.path.islink(link) and os.unlink(link)
        os.symlink(out, link)
    sys.path.insert(0, f'{ROOT}/studio')
    import library
    library.make_drone({'name': name, 'about': about, 'group': group, 'sensors': sensors, 'frame': f'frame_{key}', 'minutes': 20}, key=key)
    import airframe
    airframe.make(key)
    size = sum(os.path.getsize(p) for p in glob.glob(f'{out}/meshes/*')) / 1e6
    print(f'{key:14} {mass:5.2f} kg  {n} rotors  arm {arm:.3f}  propeller {prop:.3f}  radius {radius:.2f}  legs {-low:.2f}  boxes {len(solid) - n}  meshes {size:.1f} MB  gains {px4["MC_ROLLRATE_K"]}/{px4["MC_PITCHRATE_K"]}', flush=True)


def config(folder, key, model, owner):
    with open(f'{folder}/model.config', 'w') as f:
        f.write(f'<?xml version="1.0"?>\n<model><name>{key}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf><description>From "{model}" by {owner} on Gazebo Fuel</description></model>\n')


def main():
    bad = 0
    ignore = f'{HOME}/PX4-Autopilot/.git/modules/Tools/simulation/gz/info/exclude'  # keep the links out of PX4's git status
    if os.path.exists(ignore) and '/models/frame_*' not in open(ignore).read():
        with open(ignore, 'a') as f:
            f.write('\n/models/frame_*\n' + ''.join(f'/models/{k}\n' for k in DRONES))
    for key in sys.argv[1:] or DRONES:
        try:
            make(key)
        except Exception as e:
            bad += 1
            print(f'{key}: {type(e).__name__}: {e}', flush=True)
    sys.exit(bool(bad))


if __name__ == '__main__':
    main()
