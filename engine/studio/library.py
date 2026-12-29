"""What the app can choose from: worlds and drones, the ones that came with it and the user's own."""
import glob
import json
import math
import os
import re
import shutil
import unicodedata
import xml.etree.ElementTree as ET

from planning import RADIUS

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
DRONES = f'{ROOT}/drones'
MODELS = os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/models')
WORLDS = {
    'lake_house': ('Lake house', 'Hillside, boulders, tall pines, a stone terrace', 'Outdoors'),
    'river_pipeline': ('River pipeline', 'A valley with a wooden bridge, pipes and a stone tunnel', 'Outdoors'),
    'solar_farm': ('Solar farm', 'Grassy hills, a barn, rows of panels', 'Outdoors'),
    'construction_site': ('Construction site', 'Brick walls, timber frames, heaps of sand', 'Outdoors'),
    'factory_hall': ('Brick factory', 'Roof beams, stairs, columns, a forklift', 'Indoors'),
    'warehouse_hall': ('Warehouse', 'Shelves, cartons, narrow aisles', 'Indoors'),
    'small_house': ('Apartment', 'Living room, bedroom, kitchen, gym', 'Indoors'),
    'cave_darpa': ('Jenolan cave', 'A real cave, scanned in 3D for the DARPA challenge', 'Underground'),
    'subway_darpa': ('Subway station', 'Halls, platforms and many stairs, from the DARPA challenge', 'Underground'),
    'finals_darpa': ('DARPA finals', 'Tunnels, city and cave joined together', 'Underground'),
    'forest_dense': ('Dense forest', '150 leaning trees with low branches', 'Simple shapes'),
    'warehouse_indoor': ('Closed storehouse', 'Shelves four levels high, aisles of 2.9 m', 'Simple shapes'),
    'city_canyon': ('City canyon', '9 high-rises, power lines, wind', 'Simple shapes'),
    'mine_tunnels': ('Mine tunnels', 'A loop, dead ends, a vertical shaft', 'Simple shapes'),
    'race_gates': ('Race track', '10 gates at different heights', 'Simple shapes'),
    'moving_obstacles': ('Moving obstacles', 'Turning posts, a sweeping bar, a pendulum', 'Simple shapes'),
}
GROUPS = ['Yours', 'Outdoors', 'Indoors', 'Underground', 'Simple shapes']
# name, about, sensors
STOCK = {
    'x500': ('X500', 'The plain frame without sensors. Lightest on the computer.', []),
    'x500_depth': ('X500 depth camera', 'A colour and a depth camera that look ahead. Can build the 3D map.', ['camera', 'depth']),
    'x500_lidar_2d': ('X500 2D lidar', 'Scans one level plane around the drone.', ['lidar2d']),
    'x500_lidar_front': ('X500 front rangefinder', 'One beam measures the distance ahead.', ['range']),
    'x500_lidar_down': ('X500 height rangefinder', 'One beam measures the distance to the ground.', ['range']),
    'x500_mono_cam': ('X500 front camera', 'A colour camera that looks ahead.', ['camera']),
    'x500_mono_cam_down': ('X500 down camera', 'A colour camera that looks at the ground.', ['camera']),
    'x500_gimbal': ('X500 gimbal', 'A camera on a gimbal with 3 axes.', ['camera']),
    'x500_vision': ('X500 visual odometry', 'PX4 gets its position from odometry instead of GPS.', []),
}
LOW = .24  # x500: the body above the ground
TOP = .29  # how much more than its own weight a drone can lift with enough reserve
DRONE_GROUPS = ['Yours', 'X500', 'Small quadcopters', 'Medium quadcopters', 'Large quadcopters', 'Hexacopters']


def slug(name, taken=()):
    s = unicodedata.normalize('NFD', name.replace('đ', 'd').replace('Đ', 'D')).encode('ascii', 'ignore').decode().lower()
    s = re.sub(r'\W+', '_', s).strip('_')[:32] or 'new'
    s = s if s[0].isalpha() else 'm_' + s
    k, n = s, 2
    while k in taken:
        k, n = f'{s}_{n}', n + 1
    return k


def text(path):
    try:
        with open(path, encoding='utf-8') as f:
            return f.read().strip()
    except OSError:
        return ''


def read(path, default=None):
    try:
        with open(path, encoding='utf-8') as f:
            return json.load(f)
    except (OSError, ValueError):
        return default


def write(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path + '.new', 'w', encoding='utf-8') as f:
        json.dump(data, f, ensure_ascii=False)
    os.replace(path + '.new', path)


def worlds():
    mine, out = read(f'{HERE}/data/worlds.json', {}), []
    for f in glob.glob(f'{ROOT}/truth/*.json'):
        k, d = os.path.basename(f)[:-5], read(f)
        if not d or not os.path.exists(f'{HERE}/data/{k}.mesh'):
            continue
        name, about, group = WORLDS.get(k) or (mine.get(k, {}).get('name', k), mine.get(k, {}).get('about', ''), 'Yours')
        (a, b), t = d['bounds'], f'{HERE}/data/thumbs/{k}.jpg'
        out.append({'key': k, 'name': name, 'about': about, 'group': group, 'start': d['start'], 'goal': d['goal'], 'route': d['route'], 'bounds': d['bounds'],
                    'size': [round(b[0] - a[0]), round(b[1] - a[1])], 'speed': d.get('speed', 2.0), 'exact': d.get('localization') == 'truth', 'roof': d.get('localization') == 'truth' or k == 'warehouse_indoor',
                    'margin': .85 if not d.get('route_clearance') else round(min(max(d['route_clearance'] - .15, .5), .85) * 20) / 20,
                    'thumb': f'/thumb/{k}?{int(os.path.getmtime(t))}' if os.path.exists(t) else None, 'mine': k in mine})
    order = list(WORLDS)
    return sorted(out, key=lambda w: (GROUPS.index(w['group']), order.index(w['key']) if w['key'] in order else -1, w['name']))


def drones():
    out = [{'key': k, 'name': n, 'about': a, 'sensors': s, 'mine': False, 'group': 'X500', 'radius': RADIUS, 'low': LOW, 'rotors': X500['rotors']} for k, (n, a, s) in STOCK.items() if os.path.isdir(f'{MODELS}/{k}')]
    for f in glob.glob(f'{DRONES}/*/drone.json'):
        d = read(f)
        if d:
            out.append({'mine': True, 'group': 'Yours', 'radius': RADIUS, 'low': LOW, 'rotors': X500['rotors'], **{k: v for k, v in d.items() if k in ('key', 'name', 'about', 'sensors', 'mine', 'group', 'radius', 'low', 'rotors', 'spec')}})
    return sorted(out, key=lambda d: (DRONE_GROUPS.index(d['group']) if d['group'] in DRONE_GROUPS else 99, -d['radius'] if d['group'] != 'X500' else 0))


def size(key):
    """Of a drone: centre to the outermost propeller tip, and how high the body is above the feet."""
    d = re.fullmatch(r'\w+', key or '') and read(f'{DRONES}/{key}/drone.json') or {}
    return d.get('radius', RADIUS), d.get('low', LOW)


# ---- own drones

def _link(name, pose, sensor, look):
    return f'''
    <link name="{name}">
      <pose relative_to="base_link">{pose}</pose>
      <inertial><mass>0.02</mass><inertia><ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial>
      <visual name="body"><geometry>{look}</geometry><material><ambient>.06 .07 .08</ambient><diffuse>.06 .07 .08</diffuse><specular>.4 .4 .4</specular></material></visual>
      {sensor}
    </link>
    <joint name="{name}_joint" type="fixed"><parent>base_link</parent><child>{name}</child></joint>'''


def _camera(name, kind, topic, fov, w, h, far):
    fmt = '<format>R_FLOAT32</format>' if kind == 'depth_camera' else ''
    return (f'<sensor name="{name}" type="{kind}"><gz_frame_id>{name}_link</gz_frame_id><topic>{topic}</topic><update_rate>15</update_rate><always_on>1</always_on>'
            f'<camera><horizontal_fov>{fov}</horizontal_fov><image><width>{w}</width><height>{h}</height>{fmt}</image><clip><near>0.1</near><far>{far}</far></clip></camera></sensor>')


def _lidar(name, topic, rows, up, down, reach, blind, rate=10):
    vertical = f'<vertical><samples>{rows}</samples><resolution>1</resolution><min_angle>{down}</min_angle><max_angle>{up}</max_angle></vertical>' if rows > 1 else ''
    return (f'<sensor name="{name}" type="gpu_lidar"><gz_frame_id>{name}_link</gz_frame_id><topic>{topic}</topic><update_rate>{rate}</update_rate><always_on>1</always_on>'
            f'<lidar><scan><horizontal><samples>360</samples><resolution>1</resolution><min_angle>-3.1329</min_angle><max_angle>3.1329</max_angle></horizontal>{vertical}</scan>'
            f'<range><min>{blind}</min><max>{reach}</max><resolution>0.01</resolution></range></lidar></sensor>')


# each takes the frame it is mounted on
SENSORS = {
    'camera': lambda f: _link('front_camera_link', f"{f['front']} 0 {f['eye']} 0 0 0", _camera('front_camera', 'camera', 'front_camera', 1.4, 960, 720, 300), '<box><size>.03 .06 .03</size></box>'),
    'down': lambda f: _link('down_camera_link', f"0 0 {-f['bottom']} 0 1.5708 0", _camera('down_camera', 'camera', 'down_camera', 1.4, 960, 720, 300), '<box><size>.03 .04 .04</size></box>'),
    'depth': lambda f: _link('depth_link', f"{f['front']} 0 {f['eye'] + .04:.3f} 0 0 0", _camera('depth', 'depth_camera', 'depth_camera', 1.4, 480, 360, 15), '<box><size>.025 .1 .025</size></box>'),
    'lidar2d': lambda f: _link('lidar2d_link', f"0 0 {f['top'] - .01:.3f} 0 0 0", _lidar('lidar2d', 'lidar_2d', 1, 0, 0, 30, _blind(f)), '<cylinder><radius>.03</radius><length>.04</length></cylinder>'),
    'lidar3d': lambda f: _link('lidar3d_link', f"0 0 {f['top']} 0 0 0", _lidar('lidar3d', 'lidar_3d', 32, .6, -.6, 40, _blind(f)), '<cylinder><radius>.045</radius><length>.06</length></cylinder>'),
}
X500 = {'key': 'x500', 'name': 'X500', 'mass': 2.06, 'radius': RADIUS, 'low': LOW, 'top': .16, 'bottom': .06, 'front': .13, 'eye': .01, 'px4': {}, 'rotors': [[.174, -.174], [-.174, .174], [.174, .174], [-.174, -.174]]}


def _blind(f):
    """A lidar does not see what is nearer than this: the propellers of its own drone."""
    return round(max(.35, f['radius'] * 1.12), 2)


def frames():
    """Bodies to build a drone on: the X500 and those of make_drones.py."""
    return [X500] + sorted(filter(None, map(read, glob.glob(f'{ROOT}/frames/*/frame.json'))), key=lambda f: f['name'])


def make_drone(spec, key=None):
    """spec: name, about, frame, sensors, payload (kg), top_speed (m/s), tilt (degrees), acc (m/s2), minutes. key: for the drones that come with the app."""
    name = (spec.get('name') or '').strip()
    if not name:
        raise ValueError('Give the drone a name first.')
    frame = next((f for f in frames() if f['key'] == spec.get('frame', 'x500')), None)
    if not frame:
        raise ValueError('This frame is not installed.')
    lim = lambda k, a, b, d: min(max(float(spec.get(k, d)), a), b)
    mass, top = frame['mass'], round(frame['mass'] * TOP, 2)
    payload, speed, tilt, acc, minutes = lim('payload', 0, top, 0), lim('top_speed', 1, 15, 8), lim('tilt', 15, 55, 40), lim('acc', 1, 8, 4), lim('minutes', 1, 60, 20)
    sensors = [s for s in SENSORS if s in spec.get('sensors', [])]
    mine = key is None
    key = key or slug(name, {d['key'] for d in drones()} | set(os.listdir(MODELS)) | set(os.listdir(DRONES) if os.path.isdir(DRONES) else []))
    box = ''
    if payload > 0:
        side = round(.05 + .09 * (payload / .6) ** (1 / 3), 3)
        i = payload * side ** 2 / 6
        box = f'''
    <link name="payload">
      <pose relative_to="base_link">0 0 {-.05 - side / 2:.3f} 0 0 0</pose>
      <inertial><mass>{payload}</mass><inertia><ixx>{i:.6f}</ixx><iyy>{i:.6f}</iyy><izz>{i:.6f}</izz></inertia></inertial>
      <visual name="box"><geometry><box><size>{side} {side} {side}</size></box></geometry><material><ambient>.77 .09 .44</ambient><diffuse>.77 .09 .44</diffuse></material></visual>
    </link>
    <joint name="payload_joint" type="fixed"><parent>base_link</parent><child>payload</child></joint>'''
    sdf = f'''<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{key}">
    <self_collide>false</self_collide>
    <include merge="true"><uri>model://{frame['key']}</uri></include>{box}{''.join(SENSORS[s](frame) for s in sensors)}
  </model>
</sdf>
'''
    spin = lambda m: (768.6 * math.sqrt(m / mass) - 150) / 850  # motor command that carries m kg
    d = {'key': key, 'name': name, 'about': (spec.get('about') or '').strip() or f"Built on the {frame['name']} frame. Carries {payload:g} kg, up to {speed:g} m/s.", 'airframe': 4001, 'mine': mine,
         'group': spec.get('group') or 'Yours', 'frame': frame['key'], 'radius': frame['radius'], 'low': frame['low'], 'rotors': frame['rotors'],
         'sensors': sensors, 'spec': {'payload': payload, 'top_speed': speed, 'tilt': tilt, 'acc': acc, 'minutes': minutes, 'sensors': sensors},
         'px4': {**frame['px4'], 'MPC_XY_VEL_MAX': speed, 'MPC_XY_CRUISE': min(speed, 5.0), 'MPC_TILTMAX_AIR': tilt, 'MPC_ACC_HOR': acc, 'MPC_ACC_HOR_MAX': acc + 1,
                 'SIM_BAT_DRAIN': round(minutes * 60), 'SIM_BAT_MIN_PCT': 0, 'MPC_THR_HOVER': round(.6 * spin(mass + payload + .02 * len(sensors)) / spin(mass), 3)}}
    os.makedirs(f'{DRONES}/{key}', exist_ok=not mine)
    with open(f'{DRONES}/{key}/model.sdf', 'w') as f:
        f.write(sdf)
    _config(key, name)
    write(f'{DRONES}/{key}/drone.json', d)
    return key


def _config(key, name):
    with open(f'{DRONES}/{key}/model.config', 'w', encoding='utf-8') as f:
        f.write(f'<?xml version="1.0"?>\n<model><name>{key}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf><description>Flight Station</description></model>\n')


def add_drone(folder, name, about=''):
    """A model folder made elsewhere: needs model.sdf with the motors of a PX4 quadcopter."""
    found = sorted(glob.glob(f'{folder}/**/model.sdf', recursive=True), key=len)
    if not found:
        raise ValueError('There is no model.sdf in this file.')
    text = open(found[0], encoding='utf-8', errors='ignore').read()
    root = ET.fromstring(text.lstrip('\ufeff \t\r\n').encode())
    if root.find('model') is None:
        raise ValueError('model.sdf has no <model> in it.')
    if 'MulticopterMotorModel' not in text and not re.search(r'<uri>(model://)?x500', text):
        raise ValueError('This model has no motors (MulticopterMotorModel), so PX4 cannot fly it.')
    import sdformat14
    if any(e for e in _check(sdformat14, found[0])):
        raise ValueError('Gazebo cannot read model.sdf: ' + '; '.join(_check(sdformat14, found[0]))[:300])
    key = slug(name, {d['key'] for d in drones()} | set(os.listdir(MODELS)) | set(os.listdir(DRONES) if os.path.isdir(DRONES) else []))
    shutil.copytree(os.path.dirname(found[0]), f'{DRONES}/{key}')
    if not os.path.exists(f'{DRONES}/{key}/model.config'):
        _config(key, name)
    kinds = {'camera': 'camera', 'depth_camera': 'depth', 'rgbd_camera': 'depth', 'gpu_lidar': 'lidar3d'}
    import airframe
    with open(airframe.make(key), 'rb') as f:
        shape = json.loads(f.read(int.from_bytes(f.read(4), 'little')))
    write(f'{DRONES}/{key}/drone.json', {'key': key, 'name': name, 'about': about or 'Imported from model.sdf.', 'airframe': 4001, 'px4': {}, 'radius': shape['radius'], 'low': shape['origin'],
                                         'rotors': [s['hub'][:2] for s in shape['spin']],
                                         'sensors': sorted({v for k, v in kinds.items() if f'type="{k}"' in text or f"type='{k}'" in text})})
    return key


def _check(sdformat, path):
    os.environ.setdefault('SDF_PATH', MODELS)
    try:
        sdformat.Root().load(path)
    except Exception as e:
        return [str(e)[:200]]
    return []


def drop_drone(key):
    if not re.fullmatch(r'\w+', key) or not read(f'{DRONES}/{key}/drone.json', {'mine': False}).get('mine', True):
        raise ValueError('Only drones that you added can be deleted.')
    link = f'{MODELS}/{key}'
    if os.path.islink(link):
        os.unlink(link)
    shutil.rmtree(f'{DRONES}/{key}')
