#!/usr/bin/env python3
"""Fly the reference route of a test world in offboard mode and score the flight.

  python3 fly_route.py                  route of the running world
  python3 fly_route.py --speed 3        faster
  python3 fly_route.py --localization gps   use only PX4's own GPS position
  python3 fly_route.py --goal 5 2 3     plan from where the drone stands to another point (Gazebo x y z)

Use it as a template: replace route() with your own planner and keep the scoring.
PX4's simulated GPS wanders by up to 0.6 m. Narrow and underground worlds have no GPS in real life, so
there the true pose from Gazebo corrects it, in place of the VIO or motion capture you would use.
The score uses the true pose from Gazebo and the obstacles in truth/WORLD.json (and .npz for mesh worlds).
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np
import rclpy
from scipy.ndimage import gaussian_filter1d
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode
from px4_msgs.msg import OffboardControlMode, TrajectorySetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

import worldlib as wl

HERE = os.path.dirname(os.path.abspath(__file__))
DRONE_RADIUS = 0.38  # x500, centre to propeller tip
DT = 0.05  # s between setpoints


def enu_to_ned(v):
    return np.array([v[1], v[0], -v[2]], float)


def route(info, args, here):
    """Waypoints in Gazebo coordinates, starting on the ground where the drone stands."""
    if not args.goal:
        return [np.array(p, float) for p in info['route']]
    return [np.array(here, float)] + wl.grid(info).plan([(here[0], here[1], here[2] + 1.5), tuple(args.goal)], args.margin)


def trajectory(route, vmax, accel=0.7, smooth=0.4):
    """Position, velocity and acceleration every DT seconds along the route.

    Slows down for corners, then rounds everything off so that the drone can follow it closely.
    """
    pts = wl.resample(route)
    d = np.diff(pts, axis=0)
    step = np.linalg.norm(d, axis=1)
    pts, d, step = np.vstack([pts[:1], pts[1:][step > 1e-6]]), d[step > 1e-6], step[step > 1e-6]
    u = d / step[:, None]
    v = np.full(len(pts), float(vmax))
    turn = np.arccos(np.clip((u[1:] * u[:-1]).sum(1), -1, 1))
    v[1:-1] = np.clip(vmax * (1 - turn / (math.pi / 2)), 0.3, vmax)
    v[0] = v[-1] = 0.3
    for i in range(1, len(v)):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2 * accel * step[i - 1]))
    for i in range(len(v) - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2 * accel * step[i]))
    t = np.append(0, np.cumsum(2 * step / (v[1:] + v[:-1])))
    now = np.arange(0, t[-1] + 2, DT)
    p = gaussian_filter1d(np.stack([np.interp(now, t, pts[:, k]) for k in range(3)], 1), smooth / DT, axis=0, mode='nearest')
    vel = np.gradient(p, DT, axis=0)
    return p, vel, np.gradient(vel, DT, axis=0)


class Flyer(Node):
    def __init__(self, info, args):
        super().__init__('fly_route')
        self.info, self.args = info, args
        self.lead = 0.6 if info.get('localization') == 'truth' else 1.2  # the setpoint waits when the drone is further behind, m
        self.i, self.phase, self.t0, self.tick, self.result, self.up = 0.0, 'wait', time.time(), 0, None, 0.0
        self.lp = self.st = self.truth = None
        self.log, self.drift, self.yaw = [], [], info['start'][3]
        self.fix, self.use_truth = np.zeros(3), (args.localization or info.get('localization', 'gps')) == 'truth'
        ns = args.ns.rstrip('/')
        out = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST, depth=1)
        # PX4 adds a version suffix to a topic name when its message has a version above 0.
        suffix = lambda m: f'_v{m.MESSAGE_VERSION}' if getattr(m, 'MESSAGE_VERSION', 0) else ''
        self.create_subscription(VehicleLocalPosition, f'{ns}/fmu/out/vehicle_local_position{suffix(VehicleLocalPosition)}', lambda m: setattr(self, 'lp', m), out)
        self.create_subscription(VehicleStatus, f'{ns}/fmu/out/vehicle_status{suffix(VehicleStatus)}', lambda m: setattr(self, 'st', m), out)
        self.p_mode = self.create_publisher(OffboardControlMode, f'{ns}/fmu/in/offboard_control_mode{suffix(OffboardControlMode)}', 10)
        self.p_sp = self.create_publisher(TrajectorySetpoint, f'{ns}/fmu/in/trajectory_setpoint{suffix(TrajectorySetpoint)}', 10)
        self.p_cmd = self.create_publisher(VehicleCommand, f'{ns}/fmu/in/vehicle_command{suffix(VehicleCommand)}', 10)
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f"/world/{info['world']}/pose/info", self.on_truth)
        self.create_timer(DT, self.loop)

    def on_truth(self, msg):
        for p in msg.pose:
            if p.name.startswith(self.args.model):
                q, o = p.position, p.orientation
                up = 1 - 2 * (o.x ** 2 + o.y ** 2)
                self.truth = (np.array([q.x, q.y, q.z]), up)
                if self.phase in ('climb', 'fly'):
                    self.log.append((q.x, q.y, q.z))
                return

    def command(self, cmd, p1=0.0, p2=0.0, p3=0.0):
        m = VehicleCommand()
        m.command, m.param1, m.param2, m.param3 = cmd, float(p1), float(p2), float(p3)
        m.target_system, m.target_component, m.source_system, m.source_component = self.args.sysid, 1, 1, 1
        m.from_external, m.timestamp = True, self.get_clock().now().nanoseconds // 1000
        self.p_cmd.publish(m)

    def setpoint(self):
        """Send where to be now; returns it in PX4's own frame."""
        now = self.get_clock().now().nanoseconds // 1000
        self.p_mode.publish(OffboardControlMode(position=True, timestamp=now))
        k = min(int(self.i), len(self.pos) - 1)
        p, v, a = self.pos[k], self.vel[k], self.acc[k]
        if self.phase != 'fly':  # straight up first: moving sideways with the feet on the ground tips the drone over
            p, v, a = np.array([self.start[0], self.start[1], self.start[2] + self.up]), np.zeros(3), np.zeros(3)
        elif self.use_truth:  # smoothed difference between PX4's estimate and the true position
            here = np.array([self.lp.x, self.lp.y, self.lp.z])
            self.fix += 0.1 * ((here - self.origin) - enu_to_ned(self.truth[0] - self.start) - self.fix)
        ned = self.origin + enu_to_ned(p - self.start) + self.fix
        if math.hypot(v[0], v[1]) > 0.3:
            want = math.atan2(v[1], v[0])
            self.yaw += np.clip((want - self.yaw + math.pi) % (2 * math.pi) - math.pi, -0.06, 0.06)
        yaw = (math.pi / 2 - self.yaw + math.pi) % (2 * math.pi) - math.pi
        f = lambda q: [float(x) for x in q]
        self.p_sp.publish(TrajectorySetpoint(position=f(ned), velocity=f(enu_to_ned(v)), acceleration=f(enu_to_ned(a)), yaw=float(yaw), timestamp=now))
        return ned

    def finish(self, ok, why):
        log = np.array(self.log) if self.log else np.zeros((0, 3))
        os.makedirs(f'{HERE}/logs', exist_ok=True)
        np.savetxt(f"{HERE}/logs/{self.info['world']}.track.csv", log, '%.3f', ',', header='x,y,z', comments='')
        if len(log):  # leave out the first and the last metre, where the ground is close on purpose
            ends = np.minimum(np.linalg.norm(log - log[0], axis=1), np.linalg.norm(log - log[-1], axis=1))
            air = log[(ends > 1.0) & (log[:, 2] > min(log[0][2], log[-1][2]) + 0.5)]
        else:
            air = log
        near = float(wl.distances(self.info, air).min()) if len(air) else float('nan')
        hit = near < self.args.radius
        self.result = {'world': self.info['world'], 'pass': bool(ok and not hit), 'why': 'touched an obstacle' if ok and hit else why,
                       'min_clearance_m': round(near, 2), 'flown_m': round(float(np.linalg.norm(np.diff(log, axis=0), axis=1).sum()), 1) if len(log) else 0,
                       'fly_s': round(time.time() - getattr(self, 't_fly', time.time()), 1), 'max_position_error_m': round(max(self.drift, default=0), 2), 'upright': round(self.truth[1], 2) if self.truth else None}

    def loop(self):
        self.tick += 1
        t = time.time() - self.t0
        if self.phase == 'wait':
            if self.st and self.st.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD and self.tick % 20 == 0:
                # After a flight PX4 stays in offboard mode and fails its checks without setpoints: go to hold.
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 4, 3)
            if self.lp and self.st and self.truth and self.lp.xy_valid and self.lp.z_valid and self.st.pre_flight_checks_pass:
                self.origin, self.start = np.array([self.lp.x, self.lp.y, self.lp.z]), self.truth[0].copy()
                try:
                    way = route(self.info, self.args, self.start)
                except ValueError as e:
                    return self.finish(False, f'no route: {e}')
                off = float(np.linalg.norm(self.start - way[0]))
                if off > 1.0:
                    return self.finish(False, f'the drone is {off:.0f} m from the start pose: restart the simulation, or give a --goal')
                top = np.array([self.start[0], self.start[1], max(way[1][2], self.start[2] + 0.8)])
                self.top = float(top[2] - self.start[2])
                self.pos, self.vel, self.acc = trajectory([top] + way[1:], self.args.speed or self.info.get('speed', 2.0))
                self.phase, self.tick = 'arm', 0
                self.get_logger().info(f'ready, about {len(self.pos) * DT:.0f} s of flight')
            elif t > self.args.wait:
                self.finish(False, f'not ready: position={bool(self.lp)} status={bool(self.st)} gazebo={bool(self.truth)} '
                                   f'checks={bool(self.st and self.st.pre_flight_checks_pass)} (is a ground station connected?)')
            return
        if self.phase == 'land':
            if self.tick % 20 == 0:
                self.command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            if self.st.arming_state == VehicleStatus.ARMING_STATE_DISARMED:
                self.finish(True, 'landed at the goal')
            elif t > self.t_land + 40:
                self.finish(False, 'did not land')
            return
        ned = self.setpoint()
        if self.phase == 'arm':
            armed = self.st.arming_state == VehicleStatus.ARMING_STATE_ARMED and self.st.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD
            if armed:
                self.phase, self.t_fly = 'climb', time.time()
                self.get_logger().info('armed, flying')
            elif self.tick >= 20 and self.tick % 20 == 0:  # repeat: the first command can get lost
                self.command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1, 6)
                self.command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1)
            if self.tick > 400:
                self.finish(False, 'could not arm')
            return
        here = np.array([self.lp.x, self.lp.y, self.lp.z])
        err = float(np.linalg.norm(ned - here))
        self.drift.append(float(np.linalg.norm(enu_to_ned(self.truth[0] - self.start) - (here - self.origin))))
        if self.truth[1] < 0.2:
            return self.finish(False, 'crashed (flipped over)')
        if self.st.nav_state != VehicleStatus.NAVIGATION_STATE_OFFBOARD:
            return self.finish(False, f'left offboard mode (nav_state {self.st.nav_state})')
        last = len(self.pos) - 1
        if self.phase == 'climb':
            self.up = min(self.up + 0.7 * DT, self.top)
            if self.up >= self.top and err < 0.2:
                self.phase = 'fly'
            elif time.time() - self.t_fly > 25:
                self.finish(False, 'did not take off')
            return
        self.i = min(self.i + np.clip(2 - 2 * err / self.lead, 0, 1), last)  # slows down when the drone falls behind
        if self.i >= last and err < 0.35:
            self.phase, self.t_land = 'land', t
            self.get_logger().info('goal reached, landing')
        elif time.time() - self.t_fly > self.args.timeout:
            self.finish(False, f'timeout at {100 * self.i / last:.0f}% of the route')


def running_world(wait=60):
    node, end = GzNode(), time.time() + wait
    while time.time() < end:  # big worlds need a while to load
        time.sleep(1)
        for t in node.topic_list():
            if t.startswith('/world/') and t.endswith('/clock'):
                return t.split('/')[2]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--world', help='default: the world that is running')
    ap.add_argument('--speed', type=float, help='m/s, default: suggested by the world')
    ap.add_argument('--goal', type=float, nargs=3, metavar=('X', 'Y', 'Z'))
    ap.add_argument('--localization', choices=('gps', 'truth'), help='default: depends on the world')
    ap.add_argument('--margin', type=float, default=0.85, help='planner clearance for --goal, m')
    ap.add_argument('--ns', default='', help='ROS namespace, e.g. /px4_1')
    ap.add_argument('--sysid', type=int, default=1)
    ap.add_argument('--model', default='x500', help='start of the Gazebo model name')
    ap.add_argument('--radius', type=float, default=DRONE_RADIUS, help='centre to propeller tip, m')
    ap.add_argument('--wait', type=float, default=40)
    ap.add_argument('--timeout', type=float, default=240)
    a = ap.parse_args()
    if not a.world:
        a.world = running_world()
        if not a.world:
            sys.exit('Gazebo is not running. Start it with ~/sim.sh WORLD.')
    path = os.path.join(HERE, 'truth', f'{a.world}.json')
    if not os.path.exists(path):
        sys.exit(f'No reference data for world {a.world!r}. See ~/sim.sh list for the test worlds.')
    rclpy.init()
    node = Flyer(wl.load(path), a)
    while rclpy.ok() and node.result is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    print(json.dumps(node.result), flush=True)
    os._exit(0 if node.result and node.result['pass'] else 1)


if __name__ == '__main__':
    main()
