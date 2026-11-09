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

    python3 localization_guard.py [--min10 25] [--min25 50] [--bad-secs 3]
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
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

DRIVING = ('NAVIGATING_TO_DECISION_POINT', 'NAVIGATING_WRONG_BRANCH', 'NAVIGATING_TO_GOAL',
           'RECENTERING_BEFORE_GOAL', 'RETURNING_TO_START', 'NAVIGATING_TO_P1', 'NAVIGATING_BRANCH')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--min10', type=float, default=25.0)
    ap.add_argument('--min25', type=float, default=50.0)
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
        i = m.info
        occ = np.array(m.data).reshape(i.height, i.width) >= 65
        g['map'] = (i, distance_transform_edt(~occ) * i.resolution)

    n.create_subscription(OccupancyGrid, '/lab/map', on_map, latched)
    n.create_subscription(LaserScan, '/scan_raw', lambda s: g.__setitem__('scan', s), 10)
    n.create_subscription(String, '/experiment/state', lambda m: g.__setitem__('state', m.data.split(':')[0]), 10)
    cmd = n.create_publisher(String, '/experiment/cmd', 10)
    log = n.get_logger()
    log.info(f'guard up: CANCEL if < {a.min10:.0f}% within 10 cm AND < {a.min25:.0f}% within 25 cm '
             f'for {a.bad_secs} s while driving')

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
        i, dist = g['map']
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        d = []
        for k, r in enumerate(s.ranges):
            if not (math.isfinite(r) and s.range_min < r < s.range_max and r > 0.18):
                continue
            ang = yaw + s.angle_min + k * s.angle_increment
            cx = int((tx + r * math.cos(ang) - i.origin.position.x) / i.resolution)
            cy = int((ty + r * math.sin(ang) - i.origin.position.y) / i.resolution)
            d.append(dist[cy, cx] if 0 <= cx < i.width and 0 <= cy < i.height else 9.9)
        if not d:
            continue
        d = np.array(d)
        p10, p25 = 100 * np.mean(d < 0.10), 100 * np.mean(d < 0.25)
        driving = g['state'] in DRIVING
        if driving and p10 < a.min10 and p25 < a.min25:
            g['bad'] += 1
            log.warn(f'poor alignment {p10:.0f}% / {p25:.0f}% ({g["bad"]}/{a.bad_secs}) in {g["state"]}')
        else:
            g['bad'] = 0
        if g['bad'] >= a.bad_secs:
            log.error(f'LOCALIZATION GUARD: {p10:.0f}% / {p25:.0f}% for {a.bad_secs} s -- sending CANCEL')
            for _ in range(3):
                cmd.publish(String(data='CANCEL'))
                time.sleep(0.1)
            g['bad'] = 0


if __name__ == '__main__':
    main()
