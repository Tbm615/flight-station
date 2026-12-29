#!/usr/bin/env python3
"""Reads the drone's Gazebo sensors, builds the 3D map with flightcore (Rust) and feeds RViz and the app.

  python3 sensors.py WORLD MODEL SOCKET

ROS topics for RViz and your own nodes; each one is only filled while somebody listens:
  /tf /tf_static /clock      map -> base_link -> the drone's other links and "sensor"; true pose, as motion capture would give
  /studio/map                the map as coloured triangles, two markers for every piece of it: "map" and "ceiling"
  /studio/drone              the shape of the drone
  /studio/cloud              point cloud of the depth camera or lidar, in frame "sensor"
  /studio/camera/compressed  camera picture, 8 per second
The app talks to it over SOCKET: lines of JSON in, [length][bytes] out.
"""
import collections
import json
import math
import os
import socket
import struct
import sys
import threading
import time

import rclpy
import sdformat14 as sdformat
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import Node as GzNode, SubscribeOptions
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CompressedImage, PointCloud2, PointField
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

import flightcore

MODELS = os.path.expanduser('~/PX4-Autopilot/Tools/simulation/gz/models')
TRUTH = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'truth')


# poses are (x, y, z), (w, x, y, z)
def turn(q, v):
    w, x, y, z = q
    a, b, c = 2 * (y * v[2] - z * v[1]), 2 * (z * v[0] - x * v[2]), 2 * (x * v[1] - y * v[0])
    return v[0] + w * a + y * c - z * b, v[1] + w * b + z * a - x * c, v[2] + w * c + x * b - y * a


def times(a, b):
    (p, (w, x, y, z)), (r, (W, X, Y, Z)) = a, b
    s = turn(a[1], r)
    return ((p[0] + s[0], p[1] + s[1], p[2] + s[2]),
            (w * W - x * X - y * Y - z * Z, w * X + x * W + y * Z - z * Y, w * Y - x * Z + y * W + z * X, w * Z + x * Y - y * X + z * W))


def back(a):
    q = (a[1][0], -a[1][1], -a[1][2], -a[1][3])
    return tuple(-v for v in turn(q, a[0])), q


def matrix(q):
    w, x, y, z = q
    return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y), 2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
            2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]


def pose(T):
    p, q = T.pos(), T.rot()
    return (p.x(), p.y(), p.z()), (q.w(), q.x(), q.y(), q.z())


class Model:
    """Links, sensors and shapes of the drone, read from its SDF. Every pose is relative to the model, or to the link for shapes."""

    def __init__(self, name):
        cfg = sdformat.ParserConfig()
        cfg.set_find_callback(lambda uri: os.path.join(MODELS, uri.replace('model://', '')))
        root = sdformat.Root()
        root.load(f'{MODELS}/{name}/model.sdf', cfg)
        m, self.links, self.sensors, self.shapes = root.model(), {}, [], []
        spin = {m.joint_by_index(i).child_name() for i in range(m.joint_count()) if m.joint_by_index(i).type() == sdformat.JointType.REVOLUTE}
        for i in range(m.link_count()):
            link = m.link_by_index(i)
            here = pose(link.semantic_pose().resolve(''))
            self.links[link.name()] = here
            for j in range(link.sensor_count()):
                s, d = link.sensor_by_index(j), {}
                kind = str(s.type()).split('.')[-1]
                if s.lidar_sensor():
                    k = s.lidar_sensor()
                    w, h, a, b, c, e = k.horizontal_scan_samples(), k.vertical_scan_samples(), *(v.radian() for v in (k.horizontal_scan_min_angle(), k.horizontal_scan_max_angle(), k.vertical_scan_min_angle(), k.vertical_scan_max_angle()))
                    d = {'w': w, 'h': h, 'angles': [a, (b - a) / max(w - 1, 1), c, (e - c) / max(h - 1, 1)], 'reach': min(k.range_max(), 40.0)}
                elif s.camera_sensor():
                    k = s.camera_sensor()
                    d = {'f': k.image_width() / 2 / math.tan(k.horizontal_fov().radian() / 2), 'reach': min(k.far_clip(), 20.0)}
                self.sensors.append({'name': s.name(), 'kind': kind, 'topic': s.topic(), 'at': times(here, pose(s.raw_pose())), **d})
            for j in range(link.visual_count()):
                v = link.visual_by_index(j)
                self.shapes.append((link.name(), pose(v.semantic_pose().resolve('')), v.geometry(), v.material()))
        self.base = 'base_link' if 'base_link' in self.links else next(iter(self.links))
        self.spin = [k for k in self.links if k in spin and k != self.base]

    def markers(self):
        out = []
        for link, (p, q), g, mat in self.shapes:
            m, kind = Marker(ns='drone', id=len(out), frame_locked=True), str(g.type()).split('.')[-1]
            c = mat.diffuse() if mat else None
            rgba = (c.r(), c.g(), c.b(), 1.0) if c else (.55, .58, .62, 1.0)
            if kind == 'MESH':
                s, uri = g.mesh_shape(), g.mesh_shape().uri()
                m.type, size = Marker.MESH_RESOURCE, (s.scale().x(), s.scale().y(), s.scale().z())
                m.mesh_resource = 'file://' + (os.path.join(MODELS, uri[8:]) if uri.startswith('model://') else os.path.join(os.path.dirname(s.file_path()), uri))
                if not c and not uri.lower().endswith('.stl'):
                    m.mesh_use_embedded_materials, rgba = True, (0.0, 0.0, 0.0, 0.0)
            elif kind == 'BOX':
                s = g.box_shape().size()
                m.type, size = Marker.CUBE, (s.x(), s.y(), s.z())
            elif kind == 'SPHERE':
                m.type, size = Marker.SPHERE, (2 * g.sphere_shape().radius(),) * 3
            elif kind == 'CYLINDER':
                s = g.cylinder_shape()
                m.type, size = Marker.CYLINDER, (2 * s.radius(), 2 * s.radius(), s.length())
            else:
                continue
            m.header.frame_id = 'base_link' if link == self.base else link
            (m.pose.position.x, m.pose.position.y, m.pose.position.z), (m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z) = p, q
            m.scale.x, m.scale.y, m.scale.z = size
            m.color.r, m.color.g, m.color.b, m.color.a = map(float, rgba)
            out.append(m)
        return MarkerArray(markers=out)


class Reader:
    def __init__(self, world, name, sock):
        self.name, self.model, self.sock, self.send_lock = name, Model(name), sock, threading.Lock()
        self.alive, self.want = True, {'map': None, 'camera': False}
        self.poses, self.spin, self.t_tf = collections.deque(maxlen=60), {}, 0
        self.map, self.packs, self.scan, self.fresh, self.lock = None, {}, None, threading.Event(), threading.Lock()
        self.last, self.still, self.t_scan = None, 0, 0
        self.todo, self.heard, self.reading = {}, 0, False
        lo, hi = json.load(open(f'{TRUTH}/{world}.json'))['bounds']
        self.bounds = [float(v) for v in lo], [float(v) for v in hi]
        n = self.node = rclpy.create_node('studio_sensors')
        keep = lambda depth: QoSProfile(depth=depth, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.p_tf, self.p_fixed, self.p_clock = n.create_publisher(TFMessage, '/tf', 20), n.create_publisher(TFMessage, '/tf_static', keep(1)), n.create_publisher(Clock, '/clock', 5)
        self.p_map, self.p_drone = n.create_publisher(MarkerArray, '/studio/map', 20), n.create_publisher(MarkerArray, '/studio/drone', keep(1))
        self.p_cloud, self.p_pic = n.create_publisher(PointCloud2, '/studio/cloud', 2), n.create_publisher(CompressedImage, '/studio/camera/compressed', 2)
        self.gz, self.on = GzNode(), {}
        self.topics = {}
        for t in self.gz.topic_list():
            info = self.gz.topic_info(t)
            self.topics[t] = next((p.msg_type_name for p in (info[0] if isinstance(info, tuple) else info)), '')
        self.eye, self.eye_topic = self.find_eye()
        self.pic_topic = next((t for s in self.model.sensors if s['kind'] == 'CAMERA' for t, k in self.topics.items() if k == 'gz.msgs.Image' and self.mine(s, t)), None)
        print('scans from', self.eye_topic, '; pictures from', self.pic_topic, flush=True)
        base = back(self.model.links[self.model.base])
        fixed = {k: times(base, v) for k, v in self.model.links.items() if k != self.model.base and k not in self.model.spin}
        if self.eye:
            fixed['sensor'] = times(base, self.eye['at'])
        self.p_fixed.publish(TFMessage(transforms=[self.frame('base_link', k, v, Time()) for k, v in fixed.items()]))
        self.p_drone.publish(self.model.markers())
        self.rotors = {k: times(base, self.model.links[k]) for k in self.model.spin}
        self.base_back = base
        self.pose_topic = f'/world/{world}/dynamic_pose/info'
        threading.Thread(target=self.work, daemon=True).start()
        threading.Thread(target=self.listen, daemon=True).start()

    # ---- which topic belongs to which sensor

    def mine(self, s, t):
        own = '/' + s['topic'].strip('/')
        return s['topic'] and (t == own or t.startswith(own + '/')) or f'/model/{self.name}_0/' in t and f"/sensor/{s['name']}/" in t

    def find_eye(self):
        """The sensor that measures distances: a lidar if there is one, else a depth camera."""
        for kinds, msg, word in ((('LIDAR', 'GPU_LIDAR'), 'gz.msgs.PointCloudPacked', ''), (('DEPTH_CAMERA', 'RGBD_CAMERA'), 'gz.msgs.Image', 'depth')):
            for s in self.model.sensors:
                if s['kind'] in kinds and s.get('w', 99) > 8:
                    for t, k in self.topics.items():
                        if k == msg and self.mine(s, t) and (s['kind'] != 'RGBD_CAMERA' or word in t.split('/')[-1]):
                            return s, t
        return None, None

    @staticmethod
    def rate(hz):
        o = SubscribeOptions()
        o.msgs_per_sec = hz
        return o

    def hear(self, name, on, kind, topic, call, hz=None):
        """Subscribes only while needed: Gazebo does not even draw a picture that nobody reads."""
        s = self.on.get(name)
        if s and not on:
            s['node'].unsubscribe(self.on.pop(name)['topic'])
        elif on and topic and (not s or time.monotonic() - s['last'] > s['wait']):
            # Gazebo sometimes overlooks the first listener of a topic, and then nothing ever arrives: ask again,
            # less and less often, because a paused simulation is silent too
            wait = min(s['wait'] * 2, 30) if s else 2
            if s:
                print('nothing from', topic, '- subscribing again', flush=True)
                s['node'].unsubscribe(topic)
            s = self.on[name] = {'topic': topic, 'last': time.monotonic(), 'wait': wait, 'node': GzNode() if s else self.gz}

            def got(m):
                s['last'], s['wait'] = time.monotonic(), 2
                call(m)
            s['node'].subscribe(kind, topic, got, *([self.rate(hz)] if hz else []))

    # ---- poses

    @staticmethod
    def frame(parent, child, T, stamp):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
        a, o = t.transform.translation, t.transform.rotation
        (a.x, a.y, a.z), (o.w, o.x, o.y, o.z) = T
        return t

    def on_pose(self, m):
        now, found = m.header.stamp.sec + m.header.stamp.nsec * 1e-9, None
        for p in m.pose:
            if p.name == f'{self.name}_0' or p.name in self.rotors:
                a, o = p.position, p.orientation
                T = (a.x, a.y, a.z), (o.w, o.x, o.y, o.z)
                if p.name in self.rotors:
                    self.spin[p.name] = T
                else:
                    found = T
        if not found:
            return
        self.poses.append((now, *found))
        if time.monotonic() - self.t_tf < .03 or not self.p_tf.get_subscription_count():
            return
        self.t_tf = time.monotonic()
        stamp = Time(sec=m.header.stamp.sec, nanosec=m.header.stamp.nsec)
        if self.p_clock.get_subscription_count():
            self.p_clock.publish(Clock(clock=stamp))
        body = times(found, self.model.links[self.model.base])
        out = [self.frame('map', 'base_link', body, stamp)]
        for k, T in self.rotors.items():
            out.append(self.frame('base_link', k, times(self.base_back, self.spin[k]) if k in self.spin else T, stamp))
        self.p_tf.publish(TFMessage(transforms=out))

    def pose_at(self, t):
        """Pose of the drone at the moment of a scan."""
        for _ in range(20):
            if self.poses and self.poses[-1][0] >= t:
                break
            time.sleep(.005)
        b = None
        for a in reversed(tuple(self.poses)):
            if a[0] <= t:
                if b is None:
                    return a[1], a[2]
                k = (t - a[0]) / max(b[0] - a[0], 1e-9)
                s = 1 if sum(x * y for x, y in zip(a[2], b[2])) >= 0 else -1
                q = [x * (1 - k) + s * y * k for x, y in zip(a[2], b[2])]
                n = math.sqrt(sum(v * v for v in q))
                return tuple(x * (1 - k) + y * k for x, y in zip(a[1], b[1])), tuple(v / n for v in q)
            b = a
        return None

    # ---- the map

    def on_scan(self, m):
        self.scan = m
        self.fresh.set()

    def work(self):
        while self.alive:
            if not self.fresh.wait(1):
                continue
            self.fresh.clear()
            m, s, now = self.scan, self.eye, time.monotonic()
            T = self.pose_at(m.header.stamp.sec + m.header.stamp.nsec * 1e-9)
            if not T:
                continue
            if isinstance(m, PointCloudPacked) and self.p_cloud.get_subscription_count():
                # RViz needs the pose of this very moment, or it shows the scan as an error until the next pose comes
                stamp = Time(sec=m.header.stamp.sec, nanosec=m.header.stamp.nsec)
                self.p_tf.publish(TFMessage(transforms=[self.frame('map', 'base_link', times(T, self.model.links[self.model.base]), stamp)]))
                self.cloud(m)
            with self.lock:
                if not self.map:
                    continue
                # a drone that stands still sees nothing new: one look a second is enough for what moves
                moved = self.last is None or math.dist(T[0], self.last[0]) > .03 or abs(sum(a * b for a, b in zip(T[1], self.last[1]))) < .99997
                self.still = 0 if moved else self.still + 1
                if self.still > 8 and now - self.t_scan < 1:
                    self.pieces(now)
                    continue
                if moved:
                    self.last = T
                self.t_scan = now
                p, q = times(T, s['at'])
                if isinstance(m, Image):
                    self.map.depth(m.data, m.width, m.height, s['f'], matrix(q), p, s['reach'], max(1, round(m.width / 320)))
                else:
                    self.map.rings(m.data, m.width, m.height, m.point_step, m.row_step, s['angles'], matrix(q), p, s['reach'], .5)
                self.pieces(now)

    def pieces(self, now):
        """Sends what changed: new terrain with every scan, terrain that only gets more exact every other second."""
        for g, b in self.map.take(64):
            g = tuple(g)
            self.packs[g] = self.todo[g] = b
            self.send(b)
        self.to_rviz()

    def to_rviz(self):
        """Called with the lock held."""
        n = self.p_map.get_subscription_count()
        if n > self.heard:
            self.todo = dict(self.packs)  # RViz has just opened: it needs everything
        self.heard = n
        if not n:
            self.todo.clear()
        now = [self.todo.pop(g) for g in list(self.todo)[:80]]
        if now:
            self.p_map.publish(flightcore.markers(now, self.bounds[0][2], self.bounds[1][2], 'map'))

    def cloud(self, m):
        c = PointCloud2(height=m.height, width=m.width, point_step=m.point_step, row_step=m.row_step, is_dense=False, data=m.data)
        c.header.stamp, c.header.frame_id = Time(sec=m.header.stamp.sec, nanosec=m.header.stamp.nsec), 'sensor'
        c.fields = [PointField(name=f.name, offset=f.offset, datatype=PointField.FLOAT32, count=1) for f in m.field if f.name in 'xyz']
        self.p_cloud.publish(c)

    # ---- the camera

    def on_picture(self, m):
        jpg = flightcore.jpeg(m.data, m.width, m.height, m.step, 640, 75)
        if self.want['camera']:
            self.send(b'\2' + jpg)
        if self.p_pic.get_subscription_count():
            out = CompressedImage(format='jpeg', data=jpg)
            out.header.stamp, out.header.frame_id = Time(sec=m.header.stamp.sec, nanosec=m.header.stamp.nsec), 'base_link'
            self.p_pic.publish(out)

    # ---- the app

    def send(self, b):
        try:
            with self.send_lock:
                self.sock.sendall(struct.pack('<I', len(b)) + b)
        except OSError:
            self.alive = False

    def listen(self):
        for line in self.sock.makefile('r'):
            new = json.loads(line)
            with self.lock:
                if new['map'] != self.want['map']:
                    self.map = flightcore.Mapper(*self.bounds, new['map']) if new['map'] and self.eye else None
                    self.packs, self.todo, self.last, self.still = {}, {}, None, 0
                    self.send(b'\1\2\0\0')  # forget the old map
                    self.p_map.publish(MarkerArray(markers=[Marker(action=Marker.DELETEALL)]))
                self.want = new
        self.alive = False

    def run(self):
        while self.alive and rclpy.ok():
            rviz = self.p_pic.get_subscription_count() > 0
            self.hear('pose', True, Pose_V, self.pose_topic, self.on_pose)
            self.hear('scan', bool(self.map) or self.p_cloud.get_subscription_count() > 0, Image if self.eye and 'f' in self.eye else PointCloudPacked, self.eye_topic, self.on_scan, 15 if self.eye and 'f' in self.eye else None)
            self.hear('picture', self.want['camera'] or rviz, Image, self.pic_topic, self.on_picture, 8)
            if self.todo or self.heard != self.p_map.get_subscription_count():
                with self.lock:
                    self.to_rviz()
            time.sleep(.1)


def main():
    rclpy.init()
    s = socket.socket(socket.AF_UNIX)
    s.connect(sys.argv[3])
    Reader(sys.argv[1], sys.argv[2], s).run()
    os._exit(0)  # the Gazebo threads do not end by themselves


if __name__ == '__main__':
    main()
