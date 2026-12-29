"""Flies the drone: talks to PX4 over ROS 2 (offboard mode) and compares with the true pose from Gazebo."""
import collections
import math
import threading
import time

import numpy as np
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from px4_msgs.msg import BatteryStatus, OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from planning import RADIUS, Track

DT = 0.05
IN_AIR = ('climb', 'hold', 'path', 'manual')
ned = lambda v: np.array([v[1], v[0], -v[2]], float)
enu = lambda v: np.array([v[1], v[0], -v[2]], float)
clock = time.monotonic  # WSL sets its wall clock forward by seconds now and then
turn = lambda a: (a + math.pi) % (2 * math.pi) - math.pi


class Pilot(Node):
    def __init__(self, event):
        super().__init__('studio_pilot')
        self.event, self.lock = event, threading.RLock()
        self.info = self.space = self.gz = self.model = None
        self.radius, self.low = RADIUS, .24  # of the drone that flies
        self.speed, self.acc, self.slow, self.guard, self.exact_pos = 2.0, 1.0, True, True, True
        self.lp = self.st = self.bat = self.pose = None
        self.seen = collections.defaultdict(float)
        self.reset()
        q = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)
        suffix = lambda m: f'_v{m.MESSAGE_VERSION}' if getattr(m, 'MESSAGE_VERSION', 0) else ''  # PX4 versions its topics
        for name, key, typ in (('vehicle_local_position', 'lp', VehicleLocalPosition), ('vehicle_status', 'st', VehicleStatus), ('battery_status', 'bat', BatteryStatus)):
            self.create_subscription(typ, f'/fmu/out/{name}{suffix(typ)}', lambda m, k=key: self.got(k, m), q)
        self.p_mode = self.create_publisher(OffboardControlMode, f'/fmu/in/offboard_control_mode{suffix(OffboardControlMode)}', 10)
        self.p_sp = self.create_publisher(TrajectorySetpoint, f'/fmu/in/trajectory_setpoint{suffix(TrajectorySetpoint)}', 10)
        self.p_cmd = self.create_publisher(VehicleCommand, f'/fmu/in/vehicle_command{suffix(VehicleCommand)}', 10)
        self.create_timer(DT, self.loop)

    def reset(self):
        self.phase, self.why, self.tick, self.since = 'off', '', 0, clock()
        self.off, self.des, self.vel, self.yaw = np.zeros(3), np.zeros(3), np.zeros(3), 0.0
        self.track = self.pending = None
        self.paused, self.top, self.end, self.look, self.meta = False, 0.0, 'land', 'path', {}
        self.stick, self.stick_t, self.log, self.err, self.flying_since = np.zeros(4), 0.0, [], 0.0, 0.0
        self.stamp, self.dt = None, 0.0

    def got(self, key, m):
        setattr(self, key, m)
        self.seen[key] = clock()

    def attach(self, info, space, model):
        with self.lock:
            self.detach()
            self.info, self.space, self.model = info, space, model
            self.exact_pos = info.get('localization', 'gps') == 'truth'
            self.gz = GzNode()
            self.gz.subscribe(Pose_V, f"/world/{info['world']}/pose/info", self.on_pose)

    def detach(self):
        with self.lock:
            self.gz = self.pose = self.lp = self.st = self.bat = None
            self.seen.clear()
            self.reset()

    def on_pose(self, msg):
        for p in msg.pose:
            if p.name == f'{self.model}_0':
                a, o = p.position, p.orientation
                w, x, y, z, h = o.w, o.x, o.y, o.z, self.low  # Gazebo gives the point between the feet; the body is above it
                self.pose = (np.array([a.x + h * 2 * (x * z + w * y), a.y + h * 2 * (y * z - w * x), a.z + h * (1 - 2 * (x * x + y * y))]), (w, x, y, z), msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9)
                self.seen['pose'] = clock()
                return

    # ---- commands from the app; each returns None or a sentence that says why not

    def fresh(self):
        now = clock()
        return all(now - self.seen[k] < s for k, s in (('lp', 2.5), ('st', 6), ('pose', 2.5)))  # PX4 repeats its status only twice a second

    def refuse(self, *phases):
        if self.phase in phases:
            return None
        return {'off': 'The simulation is not running.', 'wait': 'The drone is not ready yet. Wait a few seconds.', 'ready': 'The drone is on the ground.', 'arm': 'The drone is taking off.',
                'climb': 'The drone is taking off.', 'land': 'The drone is landing.', 'crash': 'The drone has crashed. Press Put the drone back.',
                'lost': 'PX4 left the control of the app. Press Land.'}.get(self.phase, 'The drone is flying.')

    def takeoff(self, height=1.6, then=None, meta=None):
        with self.lock:
            no = self.refuse('ready')
            if no:
                return no
            p = self.pose[0]
            self.des, self.vel, self.top, self.pending, self.meta = p.copy(), np.zeros(3), p[2] + max(height, .8), then, meta or {'algo': None}
            self.off, self.yaw, self.log, self.paused = self.offset(), self.heading(), [], False
            self.go('arm')

    def fly(self, route, algo=None, end='land', look='path'):
        """Follow a route that starts where the drone is (above it when it stands on the ground)."""
        with self.lock:
            no = self.refuse('ready', 'hold', 'path', 'manual')
            if no:
                return no
            here = self.pose[0]
            if np.linalg.norm(np.asarray(route[0])[:2] - here[:2]) > 1.5:
                return 'The drone has moved away from the start of the route. Plan it again.'
            tr = Track(route, self.space, self.acc, self.slow)
            meta = {'algo': algo, 'plan': tr.p[::max(1, tr.n // 400)].round(2).tolist(), 'planned': round(tr.length, 1)}
            self.end, self.look = end, look
            if self.phase == 'ready':
                return self.takeoff(route[0][2] - here[2], tr, meta)
            tr.v = max(float(self.vel @ tr.t[0]), 0.0)
            self.meta = meta
            self.track, self.paused = tr, False
            self.go('path')

    def pause(self, on):
        with self.lock:
            no = self.refuse('path')
            if no:
                return no
            self.paused = bool(on)

    def hold(self):
        with self.lock:
            no = self.refuse('path', 'manual', 'hold')
            if no:
                return no
            self.go('hold')

    def manual(self, on):
        with self.lock:
            no = self.refuse('hold', 'path', 'manual')
            if no:
                return no
            self.stick[:] = 0
            self.go('manual' if on else 'hold')

    def sticks(self, v):
        """Forward, left, up, turn: each from -1 to 1."""
        self.stick, self.stick_t = np.clip(np.nan_to_num(np.array(v, float)), -1, 1), clock()

    def land(self):
        with self.lock:
            no = self.refuse('climb', 'hold', 'path', 'manual', 'lost', 'land')
            if no:
                return no
            self.go('land')

    def kill(self):
        with self.lock:
            self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0, 21196)
            self.meta['killed'] = True

    # ---- the 20 Hz loop

    def go(self, phase, why=''):
        self.phase, self.why, self.tick, self.since = phase, why, 0, clock()
        self.event('phase', phase)

    def offset(self):
        return np.array([self.lp.x, self.lp.y, self.lp.z]) - ned(self.pose[0])

    def heading(self):
        w, x, y, z = self.pose[1]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def upright(self):
        _, x, y, _ = self.pose[1]
        return 1 - 2 * (x * x + y * y)

    def command(self, cmd, *p):
        m = VehicleCommand(command=cmd, target_system=1, target_component=1, source_system=1, source_component=1, from_external=True)
        for i, v in enumerate(p, 1):
            setattr(m, f'param{i}', float(v))
        self.p_cmd.publish(m)

    def send(self, p, v, a):
        if self.exact_pos:  # smoothed difference between PX4's estimate and the true position, as a VIO or mocap would give
            self.off += 0.1 * (self.offset() - self.off)
        sp = ned(p) + self.off
        f = lambda q: [float(x) for x in q]
        self.p_mode.publish(OffboardControlMode(position=True))
        self.p_sp.publish(TrajectorySetpoint(position=f(sp), velocity=f(ned(v)), acceleration=f(ned(a)), yaw=float(turn(math.pi / 2 - self.yaw))))  # no timestamp: PX4 fills in its own time
        self.err = float(np.linalg.norm(sp - np.array([self.lp.x, self.lp.y, self.lp.z])))
        self.des, self.vel = np.asarray(p, float), np.asarray(v, float)

    def face(self, v):
        want = None
        if isinstance(self.look, (list, tuple)):
            want = math.atan2(self.look[1] - self.des[1], self.look[0] - self.des[0])
        elif self.look == 'path' and math.hypot(v[0], v[1]) > .3:
            want = math.atan2(v[1], v[0])
        if want is not None:
            self.yaw = turn(self.yaw + float(np.clip(turn(want - self.yaw), -1.5 * self.dt, 1.5 * self.dt)))

    def loop(self):
        with self.lock:
            try:
                self.step()
            except Exception as e:  # never let the setpoint stream die silently
                self.get_logger().error(f'{type(e).__name__}: {e}')
                if self.phase in IN_AIR:
                    self.go('land', f'Error in the engine: {e}')

    def step(self):
        self.tick += 1
        if self.info is None:
            return
        if not self.fresh():
            if self.phase != 'off':
                if self.phase in IN_AIR + ('arm', 'land'):
                    self.finish('Lost the simulation')
                self.go('off')
            return
        # Motion follows the clock of the simulation, which can run slower than real time.
        stamp = self.pose[2]
        self.dt = float(np.clip(stamp - self.stamp, 0, .15)) if self.stamp is not None else 0.0
        self.stamp = stamp
        armed, offboard = self.st.arming_state == VehicleStatus.ARMING_STATE_ARMED, self.st.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
        if self.phase in IN_AIR + ('land', 'lost') and self.tick % 2 == 0:
            self.log.append((*self.pose[0], clock()))
        if self.phase in ('off', 'wait', 'ready'):
            if self.upright() < .3:
                return self.go('crash', 'The drone lies upside down.')
            if offboard and not armed and self.tick % 20 == 0:  # PX4 fails its checks in offboard mode without setpoints
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 4, 3)
            ok = self.lp.xy_valid and self.lp.z_valid and self.st.pre_flight_checks_pass
            if ok != (self.phase == 'ready') or self.phase == 'off':
                self.go('ready' if ok else 'wait')
            return
        if self.phase == 'crash':
            if self.upright() > .9 and not armed and self.tick > 40:
                self.go('wait')
            return
        if self.phase in IN_AIR + ('land', 'lost') and not armed:
            fell = self.upright() < .5
            self.finish('The drone flipped over' if fell else 'Motors cut' if self.meta.get('killed') else None)
            return self.go('crash', 'The drone flipped over.') if fell else self.go('wait')
        if self.phase == 'land':
            if self.tick % 20 == 1 and self.st.nav_state != VehicleStatus.NAVIGATION_STATE_AUTO_LAND:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            return
        if self.phase == 'lost':
            return
        if self.phase == 'arm':
            self.send(self.des, np.zeros(3), np.zeros(3))
            if armed and offboard:
                self.flying_since = clock()
                self.go('climb')
            elif self.tick >= 20 and self.tick % 20 == 0:
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
            if self.tick > 300:
                self.go('wait')
                self.event('error', 'PX4 refuses to take off. See its messages with: tmux attach -t px4sim')
            return
        if self.upright() < .2:
            self.kill()
            return
        if not offboard:
            if self.tick > 10:
                self.go('lost', 'PX4 left the control of the app.')
                self.event('error', 'PX4 left the control of the app. Press Land.')
            return
        if self.dt < 1e-3:  # no new pose since the last time: repeat
            return self.send(self.des, self.vel, np.zeros(3))
        dt = self.dt
        if self.phase == 'climb':  # straight up: moving sideways with the feet on the ground tips the drone over
            up = min(self.des[2] + .8 * dt, self.top)
            self.send((self.des[0], self.des[1], up), (0, 0, .8 if up < self.top else 0), np.zeros(3))
            if up >= self.top and self.err < .25:
                self.track, self.pending = self.pending, None
                self.go('path' if self.track else 'hold')
            elif self.tick > 900:
                self.go('land', 'Could not climb')
        elif self.phase == 'hold':
            v = self.vel * .85 if np.linalg.norm(self.vel) > .05 else np.zeros(3)
            self.send(self.des + v * dt, v, np.zeros(3))
        elif self.phase == 'path':
            lead = max(.6 if self.exact_pos else 1.2, .35 * self.track.v)
            p, v, a = self.track.step(dt, 0 if self.paused else self.speed, float(np.clip(2 - 2 * self.err / lead, 0, 1)))
            self.face(v)
            self.send(p, v, a)
            if self.track.done and self.err < .35:
                self.meta['arrived'] = True
                self.track.v = 0
                self.event('arrived', self.end)
                self.vel = np.zeros(3)
                self.go('land' if self.end == 'land' else 'hold')
        elif self.phase == 'manual':
            self.send(*self.by_hand())

    def by_hand(self):
        s = self.stick if clock() - self.stick_t < .5 else np.zeros(4)  # nobody at the controls: stop
        c, n = math.cos(self.yaw), math.sin(self.yaw)
        want = np.array([c * s[0] - n * s[1], n * s[0] + c * s[1], 0]) * self.speed
        want[2] = np.clip(s[2] * self.speed, -1.2, 2.0)
        self.yaw = turn(self.yaw + s[3] * 1.2 * self.dt)
        dv = want - self.vel
        lim = 2.0 * max(self.acc, 1) * self.dt
        v = self.vel + dv * min(1, lim / max(np.linalg.norm(dv), 1e-9))
        here = self.pose[0]
        if self.guard:  # slide along obstacles instead of into them
            for _ in range(2):
                ahead = here + v * (.35 + np.linalg.norm(v) / (2 * 2.0 * max(self.acc, 1)))
                room = self.space.distance(ahead) - self.radius - .37
                if room < 0:
                    away = self.space.push(ahead)
                    v = v - min(v @ away, 0) * away + away * min(-room, .5) * .6
        p = self.des + v * self.dt
        lag = p - here
        if np.linalg.norm(lag) > 1.5:  # do not run away from the drone
            p = here + lag / np.linalg.norm(lag) * 1.5
        return p, v, (v - self.vel) / self.dt * .5

    # ---- results

    def finish(self, problem):
        log = np.array(self.log) if len(self.log) > 5 else None
        if log is None:
            return
        xyz = log[:, :3]
        ends = np.minimum(np.linalg.norm(xyz - xyz[0], axis=1), np.linalg.norm(xyz - xyz[-1], axis=1))
        air = xyz[(ends > 1.0) & (xyz[:, 2] > min(xyz[0][2], xyz[-1][2]) + .5)]
        near = self.space.exact(air) if len(air) else np.array([9.0])
        k = int(near.argmin())
        hit = bool(near[k] < self.radius)
        self.event('flight', {'world': self.info['world'], 'drone': self.model, 'algo': self.meta.get('algo'), 'speed': self.speed,
                              'length': round(float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()), 1), 'seconds': round(float(log[-1, 3] - log[0, 3]), 1),
                              'clearance': round(float(min(near[k], 5)), 2), 'closest': air[k].round(2).tolist() if len(air) else None,
                              'ok': not problem and not hit and bool(self.meta.get('arrived', not self.meta.get('algo'))),
                              'why': problem or ('Hit an obstacle' if hit else 'Arrived' if self.meta.get('arrived') else 'Stopped on the way' if self.meta.get('algo') else 'By hand'),
                              'plan': self.meta.get('plan', []), 'track': xyz[::max(1, len(xyz) // 600)].round(2).tolist()})
        self.log = []

    def telemetry(self):
        d = {'phase': self.phase, 'why': self.why, 'paused': self.paused, 'speed_set': self.speed}
        pose, lp = self.pose, self.lp
        if self.phase != 'off' and pose and lp:
            p = pose[0]
            d.update(p=p.round(3).tolist(), q=[round(float(v), 4) for v in pose[1]], v=round(math.hypot(lp.vx, lp.vy, lp.vz), 2), vz=round(-lp.vz, 2),
                     yaw=round(math.degrees(self.heading())), clear=round(min(self.space.distance(p), 5.0), 2), agl=max(round(float(p[2] - self.low - self.space.ground(p)), 2), 0),
                     drift=round(float(np.linalg.norm(self.offset() - self.off)), 2))
            if self.bat:
                d['battery'] = round(float(self.bat.remaining) * 100)
            if self.track and self.phase == 'path':
                d.update(progress=round(self.track.s / max(self.track.length, .01), 4), left=round(self.track.length - self.track.s, 1),
                         limit=round(float(min(self.track.lim[min(int(self.track.s / self.track.ds), self.track.n)], 12)), 2))
        return d
