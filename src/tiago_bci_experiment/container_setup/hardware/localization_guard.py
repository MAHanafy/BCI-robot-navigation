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

    python3 localization_guard.py [--min-score 50] [--window 4] [--fast-score 30]

2026-11-20: scores every scan (up to 5/s) and judges a time window instead of
counting consecutive 1 s samples, which one transitional good-looking sample
could reset (it missed the 19 Nov tape crossing; replaying the recording, the
old rule itself would have stopped it 4 s in). Rules, while driving: >= 75% of
the scans in the last 4 s below 50%, or every scan in the last 2 s below 30%.
Logs one summary line per second and publishes /lab/alignment.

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
from std_msgs.msg import Float32, String
from collections import deque
from tf2_ros import Buffer, TransformListener

DRIVING = ('NAVIGATING_TO_DECISION_POINT', 'NAVIGATING_WRONG_BRANCH', 'NAVIGATING_TO_GOAL',
           'RECENTERING_BEFORE_GOAL', 'RETURNING_TO_START', 'NAVIGATING_TO_P1', 'NAVIGATING_BRANCH')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--min-score', type=float, default=50.0,
                    help='clutter-robust alignment (%%) counted as bad')
    ap.add_argument('--window', type=float, default=4.0, help='seconds judged for the sustained rule')
    ap.add_argument('--bad-share', type=float, default=0.75, help='share of bad scans in the window that trips')
    ap.add_argument('--fast-score', type=float, default=30.0, help='fast rule: every scan below this ...')
    ap.add_argument('--fast-window', type=float, default=2.0, help='... for this many seconds trips')
    ap.add_argument('--rate', type=float, default=5.0, help='scans scored per second (max)')
    ap.add_argument('--stale', type=float, default=2.0,
                    help='no laser scan for this many seconds: CANCEL while driving, warn otherwise')
    ap.add_argument('--trip-cmd', default='PAUSE', choices=['PAUSE', 'CANCEL'],
                    help='sent on an alignment trip: PAUSE (default since 2026-11-21: the coordinator stops the '
                         'leg, re-finds the pose and carries on) or CANCEL (ends the trial)')
    ap.add_argument('--odom-topic', default='/mobile_base_controller/odom')
    a = ap.parse_args()

    rclpy.init(args=['--ros-args', '-r', '/tf:=/lab/tf', '-r', '/tf_static:=/lab/tf_static',
                     '-r', '/clock:=/lab/clock', '-p', 'use_sim_time:=true'])
    n = rclpy.create_node('lab_localization_guard')
    buf = Buffer()
    TransformListener(buf, n)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    g = {'state': 'UNKNOWN', 'hist': deque(), 'quiet_until': 0.0}

    def on_map(m):
        g['map'] = MapScorer.from_grid_msg(m)

    n.create_subscription(OccupancyGrid, '/lab/map', on_map, latched)
    # 2026-11-20: after a Wi-Fi stall the robot's laser stream stopped for good while odometry
    # recovered; with no scans this loop judged nothing, so a moving robot would not have been
    # stopped. Track arrival time and treat a silent laser as a failure.
    g['scan_t'] = time.time()
    g['stale_warned'] = 0.0
    n.create_subscription(LaserScan, '/scan_raw',
                          lambda s: (g.__setitem__('scan', s), g.__setitem__('scan_t', time.time())), 10)
    # Motion (2026-11-21): the guard's job is to stop a robot that MOVES on a bad pose. A robot held
    # still by the coordinator's gate (round 5: held at C6, cancelled 3 s later) is already safe,
    # and the coordinator re-finds the pose then.
    from nav_msgs.msg import Odometry
    g['moved_t'] = 0.0

    def on_odom(m):
        if abs(m.twist.twist.linear.x) > 0.03 or abs(m.twist.twist.angular.z) > 0.08:
            g['moved_t'] = time.time()
    n.create_subscription(Odometry, a.odom_topic, on_odom, 10)
    g['still_warned'] = 0.0
    n.create_subscription(String, '/experiment/state', lambda m: g.__setitem__('state', m.data.split(':')[0]), 10)
    cmd = n.create_publisher(String, '/experiment/cmd', 10)
    # The coordinator reads this to refuse departures on poor localization.
    align_pub = n.create_publisher(Float32, '/lab/alignment', 10)
    log = n.get_logger()
    log.info(f'guard up (per scan, <= {a.rate:.0f}/s): {a.trip_cmd} while moving if >= {a.bad_share:.0%} of the last '
             f'{a.window:.0f} s are below {a.min_score:.0f}%, or all of the last {a.fast_window:.0f} s below '
             f'{a.fast_score:.0f}%; publishing /lab/alignment')

    last_eval, last_log, last_stamp = 0.0, 0.0, None
    sec = []
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.02)
        now = time.time()
        quiet = now - g['scan_t']
        if 'map' in g and quiet > a.stale:
            if g['state'] in DRIVING and now >= g['quiet_until']:
                # PAUSE, not CANCEL (2026-11-20): a Wi-Fi gap (4.2 s) is not a localization
                # failure. The coordinator stops the leg and re-sends it through the departure
                # gate once alignment is good again (or aborts after its hold time).
                log.error(f'LOCALIZATION GUARD: no laser scan for {quiet:.1f} s in {g["state"]} -- sending PAUSE')
                for _ in range(3):
                    cmd.publish(String(data='PAUSE'))
                    time.sleep(0.1)
                g['hist'].clear()
                g['quiet_until'] = now + 5.0
            elif now - g['stale_warned'] >= 5.0:
                log.warn(f'NO LASER: no scan for {quiet:.0f} s (state {g["state"]}); the robot must not drive')
                g['stale_warned'] = now
            continue
        if 'map' not in g or 'scan' not in g:
            continue
        s = g['scan']
        stamp = (s.header.stamp.sec, s.header.stamp.nanosec)
        now = time.time()
        if stamp == last_stamp or now - last_eval < 1.0 / a.rate:
            continue
        last_stamp, last_eval = stamp, now
        # Pose at the scan's own time; non-blocking (the old 0.2 s blocking lookup
        # starved the TF listener). Fall back to the latest pose.
        tf = None
        for when in (Time.from_msg(s.header.stamp), Time()):
            try:
                tf = buf.lookup_transform('map', s.header.frame_id, when)
                break
            except Exception:
                continue
        if tf is None:
            continue
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        r = g['map'].score(tx, ty, yaw, s.ranges, s.angle_min, s.angle_increment, range_min=s.range_min)
        if not r['beams'] or math.isnan(r['score']):
            continue
        sc = r['score']
        align_pub.publish(Float32(data=float(sc)))
        driving = g['state'] in DRIVING
        sec.append(sc)
        if now - last_log >= 1.0:   # one line per second: what the guard saw
            log.info(f"align {min(sec):3.0f}..{max(sec):3.0f}% ({len(sec)} scans; walls {r['match']}, through walls "
                     f"{r['long']}, clutter {r['short']}) state {g['state']}")
            sec, last_log = [], now
        h = g['hist']
        if not driving:
            h.clear()
            continue
        h.append((now, sc))
        while h and now - h[0][0] > a.window:
            h.popleft()
        span = h[-1][0] - h[0][0] if h else 0.0
        bad = [x for _, x in h if x < a.min_score]
        recent = [x for t, x in h if now - t <= a.fast_window]
        rec_span = now - min(t for t, _ in h if now - t <= a.fast_window) if recent else 0.0
        trip = None
        if span >= a.window - 1.0 and len(bad) >= a.bad_share * len(h):
            trip = f'{len(bad)}/{len(h)} scans below {a.min_score:.0f}% over {span:.1f} s'
        elif rec_span >= a.fast_window - 0.3 and recent and max(recent) < a.fast_score:
            trip = f'all {len(recent)} scans below {a.fast_score:.0f}% over {rec_span:.1f} s'
        if trip and now - g['moved_t'] > 1.5:
            if now - g['still_warned'] >= 5.0:
                log.warn(f'LOCALIZATION GUARD: {trip} (latest {sc:.0f}%) in {g["state"]}, robot still -- no command '
                         f'(the coordinator holds and re-finds the pose)')
                g['still_warned'] = now
            continue
        if trip and now >= g['quiet_until']:
            log.error(f'LOCALIZATION GUARD: {trip} (latest {sc:.0f}%) in {g["state"]} -- sending {a.trip_cmd}')
            for _ in range(3):
                cmd.publish(String(data=a.trip_cmd))
                time.sleep(0.1)
            h.clear()
            g['quiet_until'] = now + 5.0


if __name__ == '__main__':
    main()
