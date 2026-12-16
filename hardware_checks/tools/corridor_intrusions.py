#!/usr/bin/env python3
"""corridor_intrusions.py -- read-only: where is the robot, and do any live laser
hits fall INSIDE the taped corridor (keepout mask free area)? Something inside the
corridor is a real obstacle Nav2 must avoid. Prints clusters of such hits."""
import math, os
import numpy as np, rclpy, yaml
from PIL import Image
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
C = '/home/user/exchange/tiago_ws/src/config'
m = yaml.safe_load(open(f'{C}/keepout_masks/hardware_room_v2_keepout_mask.yaml'))
mask = np.array(Image.open(f'{C}/keepout_masks/' + m['image']).convert('L'))
res, org = m['resolution'], m['origin']
wps = yaml.safe_load(open(f'{C}/waypoints/hardware_room_v2_waypoints.yaml'))['waypoints']
rclpy.init(args=['--ros-args', '-r', '/tf:=/lab/tf', '-r', '/tf_static:=/lab/tf_static'])
n = rclpy.create_node('lab_intrusions', enable_rosout=False)
buf = Buffer(); TransformListener(buf, n)
g = {}
n.create_subscription(LaserScan, '/scan_raw', lambda s: g.__setitem__('s', s), 10)
for _ in range(100):
    rclpy.spin_once(n, timeout_sec=0.1)
    if 's' in g:
        try:
            t = buf.lookup_transform('map', g['s'].header.frame_id, Time()); rb = buf.lookup_transform('map', 'base_footprint', Time()); break
        except Exception: pass
s = g['s']; q = t.transform.rotation
yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); lx, ly = t.transform.translation.x, t.transform.translation.y
bx, by = rb.transform.translation.x, rb.transform.translation.y
near = min(wps, key=lambda k: math.hypot(wps[k]['x']-bx, wps[k]['y']-by))
print(f'robot at ({bx:.2f}, {by:.2f}), heading {math.degrees(yaw):.0f} deg; nearest waypoint {near} '
      f'({math.hypot(wps[near]["x"]-bx, wps[near]["y"]-by):.2f} m away)')
r = np.array(s.ranges); a = s.angle_min + np.arange(len(r))*s.angle_increment
ok = np.isfinite(r) & (r > 0.18) & (r < 10)
px, py = lx + r[ok]*np.cos(yaw+a[ok]), ly + r[ok]*np.sin(yaw+a[ok])
c = ((px-org[0])/res).astype(int); rr = mask.shape[0]-1-((py-org[1])/res).astype(int)
inb = (c >= 0) & (c < mask.shape[1]) & (rr >= 0) & (rr < mask.shape[0])
inside = np.zeros(len(px), bool); inside[inb] = mask[rr[inb], c[inb]] > 0
pts = np.c_[px[inside], py[inside]]
print(f'{inside.sum()} of {len(px)} laser hits are INSIDE the corridor')
if len(pts):
    order = np.argsort(np.arctan2(pts[:,1]-by, pts[:,0]-bx)); pts = pts[order]
    groups = np.split(pts, np.flatnonzero(np.hypot(*np.diff(pts, axis=0).T) > 0.3)+1)
    for gp in groups:
        cx, cy = gp.mean(0)
        k = min(wps, key=lambda w: math.hypot(wps[w]['x']-cx, wps[w]['y']-cy))
        print(f'  {len(gp):3d} hits around ({cx:.2f}, {cy:.2f}), {math.hypot(cx-bx, cy-by):.1f} m from robot, '
              f'size {np.ptp(gp[:,0]):.2f} x {np.ptp(gp[:,1]):.2f} m, nearest waypoint {k}')
