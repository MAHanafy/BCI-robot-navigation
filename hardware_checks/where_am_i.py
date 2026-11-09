#!/usr/bin/env python3
"""where_am_i.py -- read-only: takes one live laser scan and scores how well it
matches the saved map if the robot stood at each maze waypoint (small x/y
grid, every 5 deg of heading). Prints the best few. Publishes nothing.

    python3 where_am_i.py [--maze hardware_room_v2]
"""
import argparse
import math
import os

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

W = '/home/user/exchange/tiago_ws/src/config'
ap = argparse.ArgumentParser()
ap.add_argument('--maze', default=os.environ.get('HW_MAZE_NAME', 'hardware_room_v2'))
a = ap.parse_args()
wps = yaml.safe_load(open(f'{W}/waypoints/{a.maze}_waypoints.yaml'))['waypoints']

rclpy.init(args=['--ros-args', '-r', '/tf:=/lab/tf', '-r', '/tf_static:=/lab/tf_static'])
n = rclpy.create_node('lab_where_am_i', enable_rosout=False)
buf = Buffer()
TransformListener(buf, n)
g = {}
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/lab/map', lambda m: g.__setitem__('map', m), latched)
n.create_subscription(LaserScan, '/scan_raw', lambda s: g.__setitem__('scan', s), 10)
lt = None
for _ in range(200):
    rclpy.spin_once(n, timeout_sec=0.05)
    if 'map' in g and 'scan' in g:
        try:
            lt = buf.lookup_transform('base_footprint', g['scan'].header.frame_id, Time())
            break
        except Exception:
            pass
if lt is None:
    raise SystemExit('no map / scan / laser transform')

m, s = g['map'], g['scan']
i = m.info
dist = distance_transform_edt(~(np.array(m.data).reshape(i.height, i.width) >= 65)) * i.resolution
lx, ly = lt.transform.translation.x, lt.transform.translation.y
q = lt.transform.rotation
lyaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
r = np.array(s.ranges)
ang = s.angle_min + np.arange(len(r)) * s.angle_increment
ok = np.isfinite(r) & (r > max(s.range_min, 0.18)) & (r < s.range_max)
r, ang = r[ok], ang[ok]
# laser hits in the base frame
bx = lx + r * np.cos(ang + lyaw)
by = ly + r * np.sin(ang + lyaw)


def score(x, y, yaw):
    c, sn = math.cos(yaw), math.sin(yaw)
    cx = ((x + c * bx - sn * by - i.origin.position.x) / i.resolution).astype(int)
    cy = ((y + sn * bx + c * by - i.origin.position.y) / i.resolution).astype(int)
    inside = (cx >= 0) & (cx < i.width) & (cy >= 0) & (cy < i.height)
    d = np.full(len(cx), 9.9)
    d[inside] = dist[cy[inside], cx[inside]]
    return 100 * np.mean(d < 0.10), 100 * np.mean(d < 0.25)


res = []
for name, w in wps.items():
    for dx in np.arange(-0.4, 0.41, 0.1):
        for dy in np.arange(-0.4, 0.41, 0.1):
            for yd in range(-180, 180, 5):
                p10, p25 = score(w['x'] + dx, w['y'] + dy, math.radians(yd))
                res.append((p10, p25, name, dx, dy, yd))
res.sort(reverse=True)
seen = set()
print(f'{len(r)} laser hits. Best match per waypoint (within 0.4 m, any heading):')
for p10, p25, name, dx, dy, yd in res:
    if name in seen:
        continue
    seen.add(name)
    print(f'  {name:10s} {p10:4.0f}% within 10 cm, {p25:4.0f}% within 25 cm  '
          f'offset ({dx:+.1f}, {dy:+.1f}) m, heading {yd:+4d} deg (waypoint yaw {math.degrees(wps[name]["yaw"]):+.0f})')
    if len(seen) >= 6:
        break
