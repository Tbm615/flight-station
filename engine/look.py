#!/usr/bin/env python3
"""Move the Gazebo window's camera once; afterwards it stays free.

  python3 look.py            next to the drone, wherever it is now
  python3 look.py start      the opening view of the running world
  python3 look.py 10 5 8     to a point (Gazebo x y z), looking at the drone
"""
import json, math, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))


def gz(*a, t=6):
    try:
        return subprocess.run(['gz', *a], capture_output=True, text=True, timeout=t).stdout
    except subprocess.TimeoutExpired:
        return ''


def drone():
    """Name-independent: the first x500-like model in the pose list, position and heading."""
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node
    world = next((t.split('/')[2] for t in gz('topic', '-l').split() if t.startswith('/world/') and t.endswith('/clock')), None)
    found, node = {}, Node()
    if world:
        node.subscribe(Pose_V, f'/world/{world}/pose/info', lambda m: found.update({p.name: p for p in m.pose if p.name.startswith(('x500', 'px4vision', 'rc_cessna', 'standard_vtol'))}))
        end = time.time() + 5
        while not found and time.time() < end:
            time.sleep(.1)
    if not found:
        return world, None
    p = next(iter(found.values()))
    q = p.orientation
    return world, (p.position.x, p.position.y, p.position.z, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))


def move(eye, at):
    d = [b - a for a, b in zip(eye, at)]
    p, y = math.atan2(-d[2], math.hypot(d[0], d[1])) / 2, math.atan2(d[1], d[0]) / 2
    q = (math.cos(p) * math.cos(y), -math.sin(p) * math.sin(y), math.sin(p) * math.cos(y), math.cos(p) * math.sin(y))
    req = f'pose: {{position: {{x: {eye[0]}, y: {eye[1]}, z: {eye[2]}}}, orientation: {{w: {q[0]}, x: {q[1]}, y: {q[2]}, z: {q[3]}}}}}'
    return gz('service', '-s', '/gui/move_to/pose', '--reqtype', 'gz.msgs.GUICamera', '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req)


def main():
    end = time.time() + 90
    while '/gui/move_to/pose' not in gz('service', '-l'):  # the window is not open yet
        if time.time() > end:
            sys.exit('No Gazebo window is open.')
        time.sleep(1)
    world, d = drone()
    a = sys.argv[1:]
    truth = f'{HERE}/truth/{world}.json'
    info = json.load(open(truth)) if os.path.exists(truth) else {}
    if a == ['start'] and info.get('view'):
        eye, at = info['view'][:3], info['view'][3:]
    elif d is None:
        sys.exit('The drone is not in the world yet.')
    elif len(a) == 3:
        eye, at = [float(v) for v in a], d[:3]
    else:
        x, y, z, yaw = d
        eye, at = [x - 4 * math.cos(yaw + .5), y - 4 * math.sin(yaw + .5), z + 1.8], [x, y, z]
    if a == ['start']:
        time.sleep(2)  # let the window finish loading
    print(move(eye, at).strip() or 'no answer from the window')


if __name__ == '__main__':
    main()
