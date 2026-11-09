#!/usr/bin/env python3
"""
record_tape_points.py -- record where each taped maze point is, using the
robot itself as the measuring tool. Run in a lab shell while mapping
(hardware_nav.launch.py mode:=slam) or navigation is running.

Park the robot with its base centre on a tape mark (centred in the
corridor), type the point's name, press Enter. The robot's pose in the map
(map -> base_footprint, read from the private /lab/tf, averaged over ~1 s)
is saved to:

    tiago_ws/hardware_checks/tape_points.yaml

Names: START, C1 ... C6, GOAL (re-recording a name overwrites it). Anything
else is saved too (e.g. extra tape corners), for checking against the mask.

Read-only with respect to the robot: it only listens on the lab network.
"""
import math
import os
import sys
import threading
import time

import rclpy
import yaml
from rclpy.qos import QoSProfile
from tf2_msgs.msg import TFMessage

OUT = os.environ.get('TAPE_POINTS_OUT', '/home/user/exchange/tiago_ws/hardware_checks/tape_points.yaml')
ORDER = ['START', 'C1', 'C2', 'C3', 'C4', 'C5', 'C6', 'GOAL']


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('tape_point_recorder', enable_rosout=False)
        self.tf = {}
        self.lock = threading.Lock()
        self.node.create_subscription(TFMessage, '/lab/tf', self._on_tf, QoSProfile(depth=100))
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _on_tf(self, msg):
        with self.lock:
            for t in msg.transforms:
                self.tf[(t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'))] = t.transform

    def pose(self):
        with self.lock:
            mo = self.tf.get(('map', 'odom'))
            ob = self.tf.get(('odom', 'base_footprint'))
        if mo is None or ob is None:
            return None
        a = yaw(mo.rotation)
        x = mo.translation.x + math.cos(a) * ob.translation.x - math.sin(a) * ob.translation.y
        y = mo.translation.y + math.sin(a) * ob.translation.x + math.cos(a) * ob.translation.y
        return x, y, a + yaw(ob.rotation)

    def averaged(self, secs=1.0):
        xs, ys, ss, cs = [], [], [], []
        t0 = time.time()
        while time.time() - t0 < secs:
            p = self.pose()
            if p:
                xs.append(p[0]); ys.append(p[1]); ss.append(math.sin(p[2])); cs.append(math.cos(p[2]))
            time.sleep(0.05)
        if not xs:
            return None
        n = len(xs)
        spread = max(math.hypot(x - sum(xs) / n, y - sum(ys) / n) for x, y in zip(xs, ys))
        return sum(xs) / n, sum(ys) / n, math.atan2(sum(ss), sum(cs)), spread, n


def main():
    rec = Recorder()
    pts = {}
    if os.path.exists(OUT):
        with open(OUT) as f:
            pts = (yaml.safe_load(f) or {}).get('points', {}) or {}
    print('Waiting for the map position (mapping or navigation must be running)...')
    t0 = time.time()
    while rec.pose() is None:
        if time.time() - t0 > 20:
            sys.exit('No map -> odom on /lab/tf after 20 s. Is hardware_nav.launch.py running in a lab shell?')
        time.sleep(0.2)
    print('Ready. Park on a tape mark, type its name (START, C1..C6, GOAL), press Enter.')
    print("Type 'list' to see what's recorded, 'q' to quit.\n")
    while True:
        todo = [n for n in ORDER if n not in pts]
        prompt = f"point name{' (next: ' + todo[0] + ')' if todo else ''}: "
        try:
            name = input(prompt).strip().upper()
        except (EOFError, KeyboardInterrupt):
            break
        if name in ('Q', 'QUIT'):
            break
        if name == 'LIST':
            for k in ORDER + sorted(set(pts) - set(ORDER)):
                if k in pts:
                    p = pts[k]
                    print(f"  {k:<6} x={p['x']:.3f} y={p['y']:.3f} yaw={p['yaw_deg']:.1f}")
            print(f"  missing: {', '.join(todo) or 'none'}")
            continue
        if not name:
            continue
        r = rec.averaged()
        if r is None:
            print('  no pose -- not saved')
            continue
        x, y, th, spread, n = r
        pts[name] = {'x': round(x, 3), 'y': round(y, 3), 'yaw_deg': round(math.degrees(th), 1),
                     'recorded': time.strftime('%Y-%m-%d %H:%M:%S')}
        with open(OUT, 'w') as f:
            yaml.safe_dump({'frame': 'map', 'map': 'src/config/maps/hardware_room.yaml',
                            'points': pts}, f, sort_keys=False)
        try:
            os.chown(OUT, *(lambda s: (s.st_uid, s.st_gid))(os.stat(os.path.dirname(os.path.dirname(OUT)))))
        except OSError:
            pass
        warn = '  <-- robot was moving? re-record' if spread > 0.02 else ''
        print(f'  saved {name}: x={x:.3f} y={y:.3f} yaw={math.degrees(th):.1f} deg '
              f'({n} samples, spread {spread * 100:.1f} cm){warn}')
    print(f'Saved points are in {OUT}')
    # Every point is written as it is recorded. Exit hard: shutting rclpy
    # down under the background spin thread aborts the process.
    os._exit(0)


if __name__ == '__main__':
    main()
