#!/usr/bin/env python3
"""relocalize_here.py -- (lab network only) search poses around where the
localizer THINKS the robot is, score each against the saved map with the
clutter-robust score (align_score.py), and report the best one.

Why (2026-11-20): on the last return leg C1 -> START the laser faces the net
and the desks behind it, sees almost no mapped wall (6-100 matches vs ~400 on
other legs), and the localizer slid 0.5 m along the corridor. Once the robot
has turned back to face C1 the view is good again (90% when on the X), but the
error is larger than the strict localizer's own search window, so it never
corrects itself. This finds the right pose from that good view.

Read-only unless --apply: then, if the best pose is clearly better and
confidently good, it is sent to /lab/initialpose (our localizer only).

    python3 relocalize_here.py            # report only
    python3 relocalize_here.py --apply    # also re-seed if confident
Exit code: 0 = already fine or re-seeded, 1 = no confident pose (operator).
"""
import argparse
import math
import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from align_score import MapScorer, laser_pose  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('--apply', action='store_true')
ap.add_argument('--along', type=float, default=0.8, help='search +- m along the heading')
ap.add_argument('--across', type=float, default=0.3, help='search +- m sideways')
ap.add_argument('--yaw', type=float, default=15.0, help='search +- deg')
ap.add_argument('--good', type=float, default=80.0, help='best must score at least this (%%)')
ap.add_argument('--gain', type=float, default=15.0, help='and beat the current pose by this many points')
ap.add_argument('--ok', type=float, default=75.0, help='current pose at/above this = already fine')
ap.add_argument('--tie', type=float, default=2.0,
                help='poses within this many points of the best count as equally good; the smallest correction wins')
ap.add_argument('--unique', type=float, default=0.0,
                help='refuse if a pose far from the best (> 0.4 m or > 8 deg) scores within this many points (0 = off)')
a = ap.parse_args()

rclpy.init(args=['--ros-args', '-r', '/tf:=/lab/tf', '-r', '/tf_static:=/lab/tf_static'])
n = rclpy.create_node('lab_relocalize_here', enable_rosout=False)
buf = Buffer()
TransformListener(buf, n)
g = {'scans': []}
latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/lab/map', lambda m: g.__setitem__('map', m), latched)
n.create_subscription(LaserScan, '/scan_raw', lambda s: g['scans'].append(s), 10)
pub = n.create_publisher(PoseWithCovarianceStamped, '/lab/initialpose', 1)

tr, t0 = None, time.time()
while time.time() - t0 < 15 and (tr is None or 'map' not in g or len(g['scans']) < 5):
    rclpy.spin_once(n, timeout_sec=0.1)
    try:
        tr = buf.lookup_transform('map', 'base_footprint', Time())
    except Exception:
        pass
if tr is None or 'map' not in g or len(g['scans']) < 5:
    print('relocalize: no map / scan / pose on the lab network'); sys.exit(1)

q = tr.transform.rotation
bx, by = tr.transform.translation.x, tr.transform.translation.y
byaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
ms = MapScorer.from_grid_msg(g['map'])
s = g['scans'][-1]
r = np.median(np.array([sc.ranges for sc in g['scans'][-5:]], dtype=float), axis=0)   # robot is still
ang0 = s.angle_min + s.angle_increment * np.arange(len(r))
valid = np.isfinite(r) & (r > 0.18) & (r < ms.max_range)


def full(x, y, yaw):
    lx, ly, lyaw = laser_pose(x, y, yaw)
    return ms.score(lx, ly, lyaw, r, s.angle_min, s.angle_increment)


def matches(x, y, yaw):   # fast coarse score: endpoints within 0.10 m of a wall
    lx, ly, lyaw = laser_pose(x, y, yaw)
    aa = lyaw + ang0[valid]
    return int(np.sum(ms.endpoint_dist(lx + r[valid] * np.cos(aa), ly + r[valid] * np.sin(aa)) < 0.10))


cur = full(bx, by, byaw)
c, si = math.cos(byaw), math.sin(byaw)
cand = []
for f in np.arange(-a.along, a.along + 1e-9, 0.05):
    for l in np.arange(-a.across, a.across + 1e-9, 0.05):
        x, y = bx + f * c - l * si, by + f * si + l * c
        for dy in np.arange(-a.yaw, a.yaw + 1e-9, 2.0):
            cand.append((matches(x, y, byaw + math.radians(dy)), f, l, dy, x, y))
cand.sort(reverse=True)
scored = [(full(x, y, byaw + math.radians(dy)), f, l, dy, x, y) for _, f, l, dy, x, y in cand[:80]]
top = max(c[0]['score'] for c in scored)
# 2026-11-20: at START facing C1 the score is nearly flat SIDEWAYS (93-97% over 0.4 m), so
# "the single best score" moved the estimate 0.25 m sideways for a 1-2 point gain while the
# robot was centred (operator). Among poses within --tie points of the best, take the
# SMALLEST correction: move only in directions the laser actually pins down.
near = [c for c in scored if c[0]['score'] >= top - a.tie]
sc, f, l, dy, x, y = min(near, key=lambda c: math.hypot(c[1], c[2]) + 0.02 * abs(c[3]))
print(f"current pose : {cur['score']:3.0f}% (walls {cur['match']}, through walls {cur['long']}, clutter {cur['short']})")
print(f"best nearby  : (smallest correction within {a.tie:.0f} points of the top {top:.0f}%)")
print(f"                {sc['score']:3.0f}% (walls {sc['match']}, through walls {sc['long']}, clutter {sc['short']}) "
      f"at {f:+.2f} m along heading, {l:+.2f} m left, {dy:+.0f} deg")

# Ambiguity check (2026-11-21, for the coordinator's automatic recovery): a re-seed is only
# safe if no clearly different pose fits the scan about as well.
far = [c for c in cand if math.hypot(c[4] - x, c[5] - y) > 0.4 or abs(c[3] - dy) > 8][:20]
runner = max((full(cx, cy, byaw + math.radians(cdy))['score'] for _, _, _, cdy, cx, cy in far), default=0.0)
print(f"far runner-up: {runner:3.0f}% (best different pose > 0.4 m / 8 deg away)")

if cur['score'] >= a.ok:
    print('RELOCALIZE: current pose already fine, nothing sent'); sys.exit(0)
if not (sc['score'] >= a.good and sc['score'] - cur['score'] >= a.gain):
    print('RELOCALIZE: no confident better pose -- operator: put the robot on the X and re-seed'); sys.exit(1)
if a.unique and runner >= sc['score'] - a.unique:
    print(f"RELOCALIZE: ambiguous (a different pose scores {runner:.0f}% vs {sc['score']:.0f}%) -- nothing sent"); sys.exit(1)
if not a.apply:
    print('RELOCALIZE: would re-seed (run with --apply)'); sys.exit(0)
m = PoseWithCovarianceStamped()
m.header.frame_id = 'map'
m.header.stamp = n.get_clock().now().to_msg()
yaw = byaw + math.radians(dy)
m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
cv = [0.0] * 36
cv[0] = cv[7] = 0.05 ** 2
cv[35] = math.radians(3) ** 2
m.pose.covariance = cv
t0 = time.time()
while pub.get_subscription_count() == 0 and time.time() - t0 < 5:
    rclpy.spin_once(n, timeout_sec=0.1)
pub.publish(m)
time.sleep(0.5)
rclpy.spin_once(n, timeout_sec=0.2)
print('RELOCALIZE: re-seeded at the best pose')
sys.exit(0)
