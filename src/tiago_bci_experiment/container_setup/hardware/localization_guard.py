#!/usr/bin/env python3
"""
localization_guard.py -- independent safety stop for supervised trials on the
real robot (lab network only). Once a second it scores how well the live
laser lines up with the saved map at the pose Nav2 is using
(map -> laser on /lab/tf, same test as localization_monitor.py). If the
score stays below BOTH limits for --bad-secs consecutive seconds while the
coordinator is driving, it sends CANCEL on /experiment/cmd: the coordinator
cancels the Nav2 goal and aborts the trial, and the base stops.

Why (2026-11-08): with the slam_toolbox scan-matching localizer, the pose
covariance stays small (<= 0.23 m) even when alignment is poor, so the
coordinator's covariance-based hardware stop is not enough on its own.
Survey with that localizer: moving 10th percentile 49% / 79% (within 10 /
25 cm), worst single second 28% / 51%. Defaults (25% / 50% for 3 s) never
trip on that survey and catch a real loss (AMCL's failures sat at 10-20% /
40% for many seconds).

    python3 localization_guard.py [--min-score 50] [--bad-secs 3]

Clutter-robust score (2026-11-19, align_score.py): the area outside the rope
changes daily (a desk, people), which pulled the old score at START to 34-45%
with the robot correctly placed, next to the old stop limits. Beams stopped
short by things not in the map are now left out; beams passing where the map
has a wall count against the pose. Calibrated on the recorded runs: true pose
median 81-86%; pose 0.3 m off median ~55%, 10 deg off ~43%. A limit of 50% for
3 s would never have tripped in the 31 min of G5 driving, and trips exactly at
the two confused stretches of the 19 Nov run (stall near C2, recovery spins at
C1). The old per-beam score is still logged for comparison.
"""
import argparse
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt  # noqa: F401  (kept for older callers)
import os
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from align_score import MapScorer  # noqa: E402
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

DRIVING = ('NAVIGATING_TO_DECISION_POINT', 'NAVIGATING_WRONG_BRANCH', 'NAVIGATING_TO_GOAL',
           'RECENTERING_BEFORE_GOAL', 'RETURNING_TO_START', 'NAVIGATING_TO_P1', 'NAVIGATING_BRANCH')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--min-score', type=float, default=50.0,
                    help='clutter-robust alignment (%%) below which a second counts as bad')
    ap.add_argument('--bad-secs', type=int, default=3)
    a = ap.parse_args()

    rclpy.init(args=['--ros-args', '-r', '/tf:=/lab/tf', '-r', '/tf_static:=/lab/tf_static',
                     '-r', '/clock:=/lab/clock', '-p', 'use_sim_time:=true'])
    n = rclpy.create_node('lab_localization_guard')
    buf = Buffer()
    TransformListener(buf, n)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    g = {'state': 'UNKNOWN', 'bad': 0}

    def on_map(m):
        g['map'] = MapScorer.from_grid_msg(m)

    n.create_subscription(OccupancyGrid, '/lab/map', on_map, latched)
    n.create_subscription(LaserScan, '/scan_raw', lambda s: g.__setitem__('scan', s), 10)
    n.create_subscription(String, '/experiment/state', lambda m: g.__setitem__('state', m.data.split(':')[0]), 10)
    cmd = n.create_publisher(String, '/experiment/cmd', 10)
    log = n.get_logger()
    log.info(f'guard up: CANCEL if clutter-robust alignment < {a.min_score:.0f}% for {a.bad_secs} s while driving')

    last = 0.0
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - last < 1.0 or 'map' not in g or 'scan' not in g:
            continue
        last = time.time()
        s = g['scan']
        try:
            tf = buf.lookup_transform('map', s.header.frame_id, Time.from_msg(s.header.stamp),
                                      timeout=Duration(seconds=0.2))
        except Exception:
            continue
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        r = g['map'].score(tx, ty, yaw, s.ranges, s.angle_min, s.angle_increment, range_min=s.range_min)
        if not r['beams'] or math.isnan(r['score']):
            continue
        sc = r['score']
        driving = g['state'] in DRIVING
        if driving and sc < a.min_score:
            g['bad'] += 1
            log.warn(f"poor alignment {sc:.0f}% (walls {r['match']}, through walls {r['long']}, clutter {r['short']}; "
                     f"old {r['old']:.0f}%) ({g['bad']}/{a.bad_secs}) in {g['state']}")
        else:
            g['bad'] = 0
        if g['bad'] >= a.bad_secs:
            log.error(f'LOCALIZATION GUARD: alignment {sc:.0f}% for {a.bad_secs} s -- sending CANCEL')
            for _ in range(3):
                cmd.publish(String(data='CANCEL'))
                time.sleep(0.1)
            g['bad'] = 0


if __name__ == '__main__':
    main()
