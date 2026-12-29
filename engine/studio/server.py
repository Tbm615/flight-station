#!/usr/bin/env python3
"""The engine of Flight Station: runs the simulation, flies the drone and answers the app on port 8717. Start it with studio.sh."""
import asyncio
import glob
import json
import math
import os
import re
import shutil
import struct
import sys
import tempfile
import threading
import time
import zipfile

import flightcore
import numpy as np
import rclpy
from aiohttp import WSMsgType, web
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor

import library as lib
import planning
import sim
from pilot import IN_AIR, Pilot
from space import NoRoute, Space, wl

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT, DATA, PORT = os.path.dirname(HERE), f'{HERE}/data', int(os.environ.get('PORT', 8717))
VERSION = lib.text(f'{HERE}/VERSION')
HOSTS = {f'{h}:{PORT}' for h in ('localhost', '127.0.0.1', '[::1]')}


class Studio:
    def __init__(self):
        self.clients, self.loop, self.helpers = set(), None, sim.Helpers()
        self.state, self.step, self.world, self.drone = 'off', '', None, None
        self.mapping = self.camera = False
        self.res, self.spaces, self.infos = .2, {}, {}
        self.flights, self.job, self.idle = lib.read(f'{DATA}/flights.json', []), None, time.monotonic()
        self.windows, self.rtf, self.busy = {'gazebo': False, 'rviz': False, 'follow': False}, None, asyncio.Lock()
        self.shaping = asyncio.Lock()
        rclpy.init()
        self.pilot = Pilot(self.on_pilot)
        self.eyes = rclpy.create_node('studio_eyes')  # big messages get their own thread, away from the control loop
        self.p_plan, self.p_track = (self.eyes.create_publisher(Path, f'/studio/{n}', 1) for n in ('plan', 'track'))
        self.patches, self.sensors, self.plan_line = {}, None, None  # patches: the scanned map, piece by piece, as sensors.py sent it
        for node in (self.pilot, self.eyes):
            ex = SingleThreadedExecutor()
            ex.add_node(node)
            threading.Thread(target=ex.spin, daemon=True).start()

    # ---- to the app

    def push(self, msg):
        if self.loop:
            self.loop.call_soon_threadsafe(self._push, msg)

    def _push(self, msg):
        for ws, q in list(self.clients):
            live = isinstance(msg, dict) or msg[0] != 1  # everything but pieces of the map, which the app must not miss
            if live and q.qsize() > 400:  # a stalled app: this would be old anyway
                continue
            q.put_nowait(msg)

    def say(self, text, kind='info'):
        self.push({'op': 'say', 'text': text, 'kind': kind})

    def status(self):
        return {'op': 'status', 'version': VERSION, 'state': self.state, 'step': self.step, 'world': self.world, 'drone': self.drone, 'mapping': self.mapping, 'camera': self.camera,
                'windows': self.windows, 'job': self.job, 'speed': self.pilot.speed, 'acc': self.pilot.acc, 'slow': self.pilot.slow, 'guard': self.pilot.guard, 'exact': self.pilot.exact_pos}

    def catalog(self):
        return {'op': 'catalog', 'worlds': lib.worlds(), 'drones': lib.drones(), 'algorithms': planning.algorithms(), 'groups': lib.GROUPS, 'frames': [{k: f[k] for k in ('key', 'name', 'mass', 'radius', 'rotors')} for f in lib.frames()],
                'flights': [{k: v for k, v in f.items() if k not in ('plan', 'track')} for f in self.flights]}

    # ---- from the ROS threads

    def on_pilot(self, kind, x):
        if kind == 'flight':
            x = {'id': int(time.time() * 1000), 'when': time.strftime('%d/%m %H:%M'), **x}
            self.flights = ([x] + self.flights)[:60]
            lib.write(f'{DATA}/flights.json', self.flights)
            self.push({'op': 'flight', 'flight': x})
        elif kind == 'phase':
            print(time.strftime('%H:%M:%S'), x, self.pilot.why, flush=True)
        elif kind == 'error':
            self.say(x, 'error')

    async def on_sensors(self, r, w):
        """sensors.py has connected: tell it what to do and pass on what it sends."""
        self.sensors = w
        self.tell()
        try:
            while True:
                b = await r.readexactly(struct.unpack('<I', await r.readexactly(4))[0])
                if b[0] == 1:
                    if b[1] == 2:
                        self.patches.clear()
                    elif not self.mapping:
                        continue
                    else:
                        self.patches[b[4:16]] = b
                self._push(b)
        except (asyncio.IncompleteReadError, ConnectionError):
            if self.sensors is w:
                self.sensors = None

    def tell(self):
        if self.sensors:
            self.sensors.write(json.dumps({'map': self.res if self.mapping else None, 'camera': self.camera}).encode() + b'\n')

    async def run_sensors(self):
        """sensors.py runs while the map, the camera or RViz needs it."""
        if self.mapping or self.camera or self.helpers.on('rviz'):
            self.helpers.start('sensors', sys.executable, f'{HERE}/sensors.py', self.world, self.drone, f'{DATA}/.sensors')
            self.tell()
        else:
            await asyncio.to_thread(self.helpers.stop, 'sensors')

    # ---- worlds

    def space(self, world):
        if world not in self.spaces:
            if not re.fullmatch(r'\w+', world) or not os.path.exists(f'{ROOT}/truth/{world}.json'):
                raise ValueError(f'There is no map "{world}".')
            if len(self.spaces) > 3:
                self.spaces.clear(), self.infos.clear()
            self.infos[world] = wl.load(f'{ROOT}/truth/{world}.json')
            self.spaces[world] = Space.of(self.infos[world])
        return self.spaces[world]

    async def attach(self, world, drone):
        sp = await asyncio.to_thread(self.space, world)
        self.world, self.drone = world, drone
        self.pilot.radius, self.pilot.low = lib.size(drone)
        self.pilot.attach(self.infos[world], sp, drone)
        self.pilot.speed = float(self.infos[world].get('speed', 2.0))

    async def adopt(self):
        """Take over a simulation that runs already."""
        s = await sim.session()
        if s and os.path.exists(f'{ROOT}/truth/{s[0]}.json'):
            await self.attach(*s)
            self.state = 'on'

    async def start(self, world, drone, window=True, speed=None):
        async with self.busy:
            if self.state != 'off':
                await self._stop()
            if drone not in {d['key'] for d in lib.drones()}:
                raise ValueError(f'There is no drone "{drone}".')
            self.state, self.step = 'starting', 'Opening the map'
            self.push(self.status())
            try:
                await self.attach(world, drone)
                if speed:
                    self.pilot.speed = min(max(float(speed), .2), 12)
                await sim.run('bash', sim.SIM, 'stop')
                await asyncio.sleep(1)
                await sim.run('bash', sim.SIM, world, f'gz_{drone}', timeout=30, env={'HEADLESS': '1'})
                t = time.monotonic()
                while self.pilot.phase != 'ready':
                    await asyncio.sleep(.4)
                    step = 'Opening the map' if not self.pilot.seen['pose'] else 'Starting PX4' if not self.pilot.seen['lp'] else 'Waiting for the sensors to settle'
                    if step != self.step:
                        self.step = step
                        self.push(self.status())
                    if time.monotonic() - t > 100 or (time.monotonic() - t > 8 and not await sim.session()):
                        why = ' '.join(await sim.errors()) or 'PX4 did not answer within 100 seconds.'
                        raise RuntimeError(f'The simulation did not start. {why}')
                self.state, self.step = 'on', ''
            except Exception:
                await self._stop()
                raise
            self.push(self.status())
        if window:
            await self.window('gazebo', True)

    async def _stop(self):
        self.state, self.step, self.mapping, self.camera = 'stopping', '', False, False
        self.push(self.status())
        self.pilot.detach()
        self.pilot.info = None
        await asyncio.to_thread(self.helpers.stop)
        await sim.run('bash', sim.SIM, 'stop')
        self.state, self.patches, self.windows = 'off', {}, {'gazebo': False, 'rviz': False, 'follow': False}
        self.push(self.status())

    async def stop(self):
        async with self.busy:
            await self._stop()

    def need_sim(self):
        if self.state != 'on':
            raise ValueError('Start the simulation first.')

    async def window(self, name, on):
        self.need_sim()
        if name == 'gazebo':
            self.windows['gazebo'] = on
            self.push(self.status())
            await sim.run('bash', sim.SIM, 'window', *([] if on else ['close']), timeout=100)
            self.windows['follow'] = False
        elif name == 'rviz':
            if on:
                self.helpers.start('rviz', 'rviz2', '-d', f'{HERE}/studio.rviz', '--ros-args', '-p', 'use_sim_time:=true', env=sim.GPU)
            else:
                await asyncio.to_thread(self.helpers.stop, 'rviz')
            await self.run_sensors()
        elif name == 'follow':
            await sim.run('bash', sim.SIM, 'follow' if on else 'free')
            self.windows['follow'] = on
        self.push(self.status())

    def sensors_of(self):
        return next((d['sensors'] for d in lib.drones() if d['key'] == self.drone), [])

    async def set_mapping(self, on, res=None):
        self.need_sim()
        if on and not set(self.sensors_of()) & {'depth', 'lidar2d', 'lidar3d'}:
            raise ValueError('This drone cannot measure distances. Choose one with a depth camera or a lidar to build a map.')
        self.mapping = on
        if on:
            self.res = float(min(max(res or self.res, .05), 1))
        self.patches.clear()
        await self.run_sensors()
        self.push(self.status())

    async def set_camera(self, on):
        self.need_sim()
        if on and not set(self.sensors_of()) & {'camera', 'down'}:
            raise ValueError('This drone has no colour camera.')
        self.camera = on
        await self.run_sensors()
        self.push(self.status())

    # ---- routes

    def size(self, m):
        return lib.size(self.drone if self.state != 'off' and self.world == m['world'] else m.get('drone'))

    def begin(self, world, low):
        """Where a route starts: above the drone, or above the start of the map when nothing runs."""
        sp = self.space(world)
        p = self.pilot.pose[0] if self.world == world and self.pilot.pose and self.pilot.phase != 'off' else np.array(self.infos[world]['start'][:3], float) + (0, 0, low)
        return sp, p.copy(), self.pilot.phase in IN_AIR and self.world == world

    def route(self, m):
        sp, p, flying = self.begin(m['world'], self.size(m)[1])
        m['radius'] = self.size(m)[0]
        margin = max(float(m.get('params', {}).get('margin', .85)), m['radius'] + .02)
        for a in (m.setdefault('params', {}), *m.get('each', {}).values()):
            a['margin'] = max(float(a.get('margin', margin)), m['radius'] + .02)  # a large drone needs more room
        if not flying:  # straight up to a free height first
            top = next((h for h in np.arange(1.0, 6, .2) if sp.distance(p + (0, 0, h)) >= margin), 1.6)
            p = p + (0, 0, max(top, min(1.6, float(m['points'][0][2]) - p[2]) if m['points'] else 1.6))
        return sp, [p, *[np.array([float(v) for v in q[:3]]) for q in m['points']]]

    def plan(self, m):
        sp, pts = self.route(m)
        t = time.perf_counter()
        r, notes = planning.plan(sp, m['algo'], pts, m['params'])
        ms = (time.perf_counter() - t) * 1000
        _, d = planning.describe(r, sp, self.pilot.speed, self.pilot.acc, self.pilot.slow, m['radius'])
        self.publish(self.p_plan, d['path'])
        return r, {'ms': round(ms), 'notes': notes, **d}

    def publish(self, pub, pts):
        m = Path()
        m.header.frame_id = 'map'
        for x, y, z in pts:
            q = PoseStamped()
            q.header.frame_id = 'map'
            q.pose.position.x, q.pose.position.y, q.pose.position.z = float(x), float(y), float(z)
            m.poses.append(q)
        pub.publish(m)

    # ---- requests of the app

    async def handle(self, m):
        op, P = m['op'], self.pilot
        if op == 'start':
            return await self.start(m['world'], m['drone'], m.get('window', True), m.get('speed'))
        if op == 'stop':
            return await self.stop()
        if op == 'window':
            return await self.window(m['name'], bool(m['on']))
        if op == 'look':
            self.need_sim()
            return await sim.run(sys.executable, f'{ROOT}/look.py', *(['start'] if m.get('start') else []))
        if op == 'mapping':
            return await self.set_mapping(bool(m['on']), m.get('res'))
        if op == 'camera':
            return await self.set_camera(bool(m['on']))
        if op == 'plan':
            return (await asyncio.to_thread(self.plan, m))[1]
        if op == 'compare':
            sp, pts = await asyncio.to_thread(self.route, m)
            return await asyncio.to_thread(planning.compare, sp, pts, m['each'], P.speed, P.acc, P.slow, m['radius'])
        if op == 'set':
            for k, lo, hi in (('speed', .2, 15), ('acc', .3, 5)):
                if k in m:
                    v = float(m[k])
                    if not math.isfinite(v):
                        raise ValueError('This value is not valid.')
                    setattr(P, k, min(max(v, lo), hi))
            for k, a in (('slow', 'slow'), ('guard', 'guard'), ('exact', 'exact_pos')):
                if k in m:
                    if k == 'exact' and P.phase in IN_AIR:
                        raise ValueError('Land before you change how the position is found.')
                    setattr(P, a, bool(m[k]))
            return self.push(self.status())
        if op == 'sticks':
            return P.sticks(m['v'])
        self_check = {'takeoff': lambda: P.takeoff(float(m.get('height', 1.6))), 'land': P.land, 'hold': P.hold, 'pause': lambda: P.pause(m['on']), 'manual': lambda: P.manual(m['on'])}
        if op in self_check:
            self.need_sim()
            no = self_check[op]()
            if no:
                raise ValueError(no)
            return
        if op == 'kill':
            self.need_sim()
            return P.kill()
        if op in ('fly', 'home'):
            self.need_sim()
            if op == 'home':
                s = self.infos[self.world]['start']
                m = {**m, 'points': [[s[0], s[1], s[2] + 1.6]], 'end': 'land', 'algo': m['algo'] if m['algo'] != 'straight' else 'a_star'}
            m['world'] = self.world
            r, d = await asyncio.to_thread(self.plan, m)
            if d['hits'] and not m.get('force'):
                return {**d, 'ask': f"This route touches an obstacle (at the narrowest place {d['clearance']:.2f} m are left). Fly it anyway?"}
            no = P.fly(r, m['algo'], m.get('end', 'land'), m.get('look', 'path'))
            if no:
                raise ValueError(no)
            return d
        if op == 'flight':
            return next((f for f in self.flights if f['id'] == m['flight']), None)
        if op == 'forget':
            self.flights = [f for f in self.flights if m.get('flight') and f['id'] != m['flight']]
            lib.write(f'{DATA}/flights.json', self.flights)
            return self.push(self.catalog())
        if op in ('routes', 'save_route', 'drop_route'):
            f = f"{DATA}/routes/{re.sub(r'[^a-zA-Z0-9_]', '', m['world'])}.json"
            routes = lib.read(f, {})
            if op != 'routes':
                name = str(m['name']).strip()[:60]
                if op == 'drop_route':
                    routes.pop(name, None)
                elif name:
                    routes[name] = [[round(float(v), 2) for v in q[:3]] for q in m['points']]
                lib.write(f, routes)
            return routes
        if op == 'make_drone':
            key = await asyncio.to_thread(lib.make_drone, m['spec'])
            self.push(self.catalog())
            return key
        if op == 'drop_drone':
            if self.drone == m['key'] and self.state != 'off':
                raise ValueError('This drone is in the running simulation. Stop the simulation first.')
            await asyncio.to_thread(lib.drop_drone, m['key'])
            return self.push(self.catalog())
        if op == 'drop_algorithm':
            if not any(a['key'] == m['key'] and not a['builtin'] for a in planning.algorithms()):
                raise ValueError('Only planners that you added can be deleted.')
            os.unlink(f"{HERE}/algorithms/{m['key']}.py")
            return self.push(self.catalog())
        if op == 'reload':
            return self.push(self.catalog())
        if op == 'import_map':
            return await self.import_map(m['name'], link=m['link'])
        if op == 'drop_map':
            return await self.drop_map(m['key'])
        if op == 'save_map':
            self.need_sim()
            if not self.mapping:
                raise ValueError('Turn the 3D map on first.')
            os.makedirs(f'{DATA}/scans', exist_ok=True)
            f = f"{DATA}/scans/{self.world}_{time.strftime('%Y%m%d_%H%M%S')}.ply"
            if not self.patches:
                raise ValueError('Nothing has been scanned yet.')
            lo, hi = self.infos[self.world]['bounds']
            await asyncio.to_thread(flightcore.save_ply, f, list(self.patches.values()), lo[2], hi[2])
            return (await sim.run('wslpath', '-w', f)).strip() or f if os.path.exists('/dev/dxg') else f
        if op == 'resend':  # the app shows another map in between and needs the whole scan again
            return [self._push(b) for b in list(self.patches.values())] and None
        if op == 'quit':
            await self.stop()
            self.loop.call_later(.5, lambda: os._exit(0))
            return
        raise ValueError(f'Unknown command {op}.')

    # ---- importing

    async def import_map(self, name, link=None, folder=None, options=None):
        if self.job:
            raise ValueError('Another map is being imported. Wait until it is done.')
        name = (name or '').strip()
        if not name:
            raise ValueError('Give the map a name first.')
        key = lib.slug(name, {os.path.basename(f)[:-5] for f in glob.glob(f'{ROOT}/truth/*.json')} | {os.path.basename(f)[:-4] for f in glob.glob(os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/worlds/*.sdf'))})
        self.job = {'name': name, 'step': 'starting'}
        self.push(self.status())

        async def work():
            try:
                p = await asyncio.create_subprocess_exec(sys.executable, f'{HERE}/importer.py', key, name, link or folder, json.dumps(options or {}),
                                                         stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
                tail = []
                async for line in p.stdout:
                    line = line.decode(errors='replace').rstrip()
                    if line.startswith('>> '):
                        self.job['step'] = line[3:]
                        self.push(self.status())
                    else:
                        tail = (tail + [line])[-40:]
                lib.write(f'{DATA}/import.log.json', tail)
                if await p.wait():
                    bad = next((x[3:] for x in tail if x.startswith('!! ')), None)
                    self.say(f"The map {name} could not be imported. {bad or 'See ' + DATA + '/import.log.json'}", 'error')
                else:
                    self.push({'op': 'imported', 'world': key})
            finally:
                if folder:
                    shutil.rmtree(folder, ignore_errors=True)
                self.job = None
                self.push(self.status()), self.push(self.catalog())
        asyncio.create_task(work())
        return key

    async def drop_map(self, key):
        mine = lib.read(f'{DATA}/worlds.json', {})
        if key not in mine:
            raise ValueError('Only maps that you imported can be deleted.')
        if key == self.world and self.state != 'off':
            raise ValueError('This map is open. Stop the simulation first.')
        mine.pop(key)
        lib.write(f'{DATA}/worlds.json', mine)
        self.spaces.pop(key, None)
        for f in (f'{ROOT}/truth/{key}.json', f'{ROOT}/truth/{key}.npz', f'{ROOT}/worlds/{key}.sdf', f'{DATA}/{key}.mesh', f'{DATA}/thumbs/{key}.jpg',
                  os.path.expanduser(f'~/PX4-Autopilot/Tools/simulation/gz/worlds/{key}.sdf')):
            if os.path.lexists(f):
                os.unlink(f)
        shutil.rmtree(f'{ROOT}/imported/{key}', ignore_errors=True)
        self.push(self.catalog())


S = None


def unpack(path, name, out):
    """Files of an upload into a folder; refuses archives that write elsewhere or are too big."""
    if not name.lower().endswith('.zip'):
        shutil.move(path, os.path.join(out, re.sub(r'[^\w.\- ]', '_', os.path.basename(name))))
        return
    try:
        z = zipfile.ZipFile(path)
    except zipfile.BadZipFile:
        raise ValueError('The zip file is damaged.')
    with z:
        if sum(i.file_size for i in z.infolist()) > 4e9:
            raise ValueError('The file unpacks to more than 4 GB.')
        for i in z.infolist():
            to = os.path.realpath(os.path.join(out, i.filename))
            if not to.startswith(os.path.realpath(out) + os.sep) or (i.external_attr >> 16) & 0o170000 == 0o120000:
                raise ValueError('The zip file has unsafe paths in it.')
        z.extractall(out)


async def upload(req):
    r = await req.multipart()
    kind, d, form = req.match_info['kind'], tempfile.mkdtemp(prefix='studio_', dir=DATA), {}
    try:
        async for part in r:
            if part.filename:
                tmp = os.path.join(d, '.upload')
                with open(tmp, 'wb') as f:
                    while chunk := await part.read_chunk(1 << 20):
                        f.write(chunk)
                await asyncio.to_thread(unpack, tmp, part.filename, d)
                form.setdefault('file', part.filename)
                if os.path.exists(tmp):
                    os.unlink(tmp)
            else:
                form[part.name] = await part.text()
        if 'file' not in form:
            raise ValueError('No file was chosen.')
        if kind == 'map':
            key = await S.import_map(form.get('name') or os.path.splitext(form['file'])[0], folder=d, options={k: form[k] for k in ('scale', 'up', 'ground') if k in form})
            d = None  # the import still needs it
        elif kind == 'drone':
            key = await asyncio.to_thread(lib.add_drone, d, form.get('name') or os.path.splitext(form['file'])[0])
            S.push(S.catalog())
        elif kind == 'algorithm':
            if not form['file'].endswith('.py'):
                raise ValueError('A planner has to be a .py file.')
            key = lib.slug(form['file'][:-3])
            if any(a['key'] == key and a['builtin'] for a in planning.algorithms()):
                raise ValueError('A planner that came with the app has this name. Rename the file.')
            shutil.move(glob.glob(f'{d}/*.py')[0], f'{HERE}/algorithms/{key}.py')
            a = next(a for a in planning.algorithms() if a['key'] == key)
            S.push(S.catalog())
            if a['error']:
                raise ValueError(f"It was added, but it has an error: {a['error']}")
        else:
            raise ValueError('This type of file is not supported.')
        return web.json_response({'key': key})
    except (ValueError, ET_ERRORS) as e:
        return web.json_response({'error': str(e)}, status=400)
    finally:
        if d:
            shutil.rmtree(d, ignore_errors=True)


from xml.etree.ElementTree import ParseError as ET_ERRORS  # noqa: E402


async def thumb(req):
    k = req.match_info['key']
    f = f'{DATA}/thumbs/{k}.jpg'
    if req.method == 'POST':  # the app sends a picture of a map that has none
        a = await req.read()
        if os.path.exists(f'{ROOT}/truth/{k}.json') and a[:3] == b'\xff\xd8\xff' and len(a) < 3e6 and not os.path.exists(f):
            os.makedirs(f'{DATA}/thumbs', exist_ok=True)
            with open(f, 'wb') as o:
                o.write(a)
        return web.Response()
    return web.FileResponse(f) if os.path.exists(f) else web.Response(status=404)


async def mesh(req):
    f = f"{DATA}/{req.match_info['key']}.mesh"
    return web.FileResponse(f, headers={'Cache-Control': 'no-cache'}) if os.path.exists(f) else web.Response(status=404)


async def drone(req):
    import airframe
    try:
        async with S.shaping:  # the first look at the library asks for all of them at once
            f = await asyncio.to_thread(airframe.make, req.match_info['key'])
    except Exception as e:
        print('airframe', req.match_info['key'], repr(e), flush=True)
        f = None
    return web.FileResponse(f[:-5] + '.jpg' if req.match_info.get('pic') else f) if f else web.Response(status=404)


async def socket(req):
    ws = web.WebSocketResponse(heartbeat=20, max_msg_size=4 << 20)
    await ws.prepare(req)
    q, me = asyncio.Queue(), None

    async def write():
        while True:
            m = await q.get()
            await (ws.send_bytes(m) if isinstance(m, bytes) else ws.send_str(json.dumps(m, ensure_ascii=False)))

    async def answer(m):
        try:
            out = {'op': 'reply', 'id': m.get('id'), 'result': await S.handle(m)}
        except (NoRoute, ValueError, RuntimeError) as e:
            out = {'op': 'reply', 'id': m.get('id'), 'error': str(e)}
        except Exception as e:
            import traceback
            traceback.print_exc()
            out = {'op': 'reply', 'id': m.get('id'), 'error': f'Error in the engine: {type(e).__name__}: {e}'}
        if m.get('id'):
            q.put_nowait(out)

    me = (ws, q)
    S.clients.add(me)
    q.put_nowait(S.catalog()), q.put_nowait(S.status())
    for b in S.patches.values():
        q.put_nowait(b)
    w = asyncio.create_task(write())
    try:
        async for m in ws:
            if m.type == WSMsgType.TEXT:
                asyncio.create_task(answer(json.loads(m.data)))
    finally:
        S.clients.discard(me)
        w.cancel()
        if not S.clients:
            S.pilot.stick[:] = 0
    return ws


async def beat():
    n, trail = 0, []
    while True:
        await asyncio.sleep(1 / 15)
        n += 1
        if S.clients:
            S.idle = time.monotonic()
            t = S.pilot.telemetry()
            S._push({'op': 't', **t})
            if t.get('p') and n % 8 == 0 and S.helpers.on('rviz'):
                trail = (trail + [t['p']])[-900:] if t['phase'] in IN_AIR + ('land',) else [t['p']]
                S.publish(S.p_track, trail)
        if n % 30 == 0:
            S._push({'op': 'machine', **sim.memory(), 'rtf': S.rtf})
        if n % 45 == 0 and S.state == 'on':
            asyncio.create_task(watch())
        if S.state == 'off' and not S.clients and not S.job and time.monotonic() - S.idle > 600:
            os._exit(0)  # nobody uses the app any more


async def watch():
    """Notices windows and simulations that were closed from outside, and measures the speed of the simulation."""
    if S.busy.locked():
        return
    if not await sim.session():
        await S.stop()
        return S.say('The simulation was closed from outside.')
    out = await sim.run('gz', 'topic', '-e', '-t', '/stats', '-n', '1', timeout=3)
    m = re.search(r'real_time_factor: ([\d.]+)', out)
    S.rtf = round(float(m[1]), 2) if m else None
    if (S.mapping or S.camera or S.helpers.on('rviz')) and not S.helpers.on('sensors'):
        await S.run_sensors()  # it has crashed: start it again
    now = {**S.windows, 'rviz': S.helpers.on('rviz'), 'gazebo': bool(await sim.run('pgrep', '-f', '^gz sim -g'))}
    if now != S.windows:
        S.windows = now
        S._push(S.status())


@web.middleware
async def only_here(req, handler):
    """No website in a browser and no other computer may use the engine: a browser always says which site asks."""
    origin = req.headers.get('Origin')
    if req.host not in HOSTS or (origin and origin.split('://')[-1] not in HOSTS) or (req.method != 'GET' and not origin):
        return web.Response(status=403, text='Only the app on this computer may use this.')
    r = await handler(req)
    if not r.prepared:
        r.headers.setdefault('Cache-Control', 'no-cache')
    return r


async def ready(app):
    global S
    os.makedirs(DATA, exist_ok=True)
    S = Studio()
    S.loop = asyncio.get_running_loop()
    if os.path.exists(f'{DATA}/.sensors'):
        os.unlink(f'{DATA}/.sensors')
    await asyncio.start_unix_server(S.on_sensors, f'{DATA}/.sensors')
    await S.adopt()
    app['beat'] = asyncio.create_task(beat())
    print(f'Flight Station engine {VERSION} on port {PORT}', flush=True)


async def done(app):
    S.helpers.stop()
    os._exit(0)  # the ROS threads do not end by themselves


def main():
    app = web.Application(middlewares=[only_here], client_max_size=2 << 30)
    app.router.add_get('/hello', lambda r: web.json_response({'app': 'flight-station', 'version': VERSION}))
    app.router.add_get('/ws', socket)
    app.router.add_get('/mesh/{key:\\w+}', mesh)
    app.router.add_get('/drone/{key:\\w+}{pic:(\\.jpg)?}', drone)
    app.router.add_route('*', '/thumb/{key:\\w+}', thumb)
    app.router.add_get('/template.py', lambda r: web.FileResponse(f'{HERE}/algorithms/_template.py', headers={'Content-Disposition': 'attachment; filename="my_planner.py"'}))
    app.router.add_post('/upload/{kind}', upload)
    app.on_startup.append(ready)
    app.on_cleanup.append(done)
    web.run_app(app, host='127.0.0.1', port=PORT, print=None)


if __name__ == '__main__':
    main()
