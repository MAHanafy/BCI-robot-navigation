#!/usr/bin/env python3
"""
localization_check.py -- gate G1 ("correct pose, aligned laser data, no
jumps") as numbers, not eyeballing. Run in a lab shell while
hardware_nav.launch.py (mode:=nav) is running. Read-only: listens on the
lab network only, never moves the robot.

Reports
  * AMCL's pose and covariance (/lab/amcl_pose)
  * how well the live laser lines up with the saved map at that pose:
    % of laser hits within 0.10 m / 0.25 m of a mapped wall, median miss
    (the same test that showed the robot's OWN localization was wrong in
    this room on 2026-11-07: 13% within 0.10 m, median miss 0.72 m)
  * distance from a named waypoint (default START), to confirm the robot
    is where the experiment thinks it is

Usage:
  python3 localization_check.py                       # vs START
  python3 localization_check.py --point C1 --watch 30 # also watch for jumps for 30 s
"""
import argparse
import math
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

import os
WP = f"/home/user/exchange/tiago_ws/src/config/waypoints/{os.environ.get('HW_MAZE_NAME', 'hardware_room_v2')}_waypoints.yaml"


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--point', default='START')
    ap.add_argument('--waypoints', default=WP)
    ap.add_argument('--watch', type=float, default=0.0, help='seconds to watch for pose jumps')
    args = ap.parse_args()

    # Score the pose Nav2 actually uses: map->base_footprint on /lab/tf (AMCL's
    # map->odom + live odometry). /lab/amcl_pose is only republished after
    # 0.1 m / 0.2 rad of motion, so after a goal's final heading alignment it
    # can be up to ~11 deg stale (2026-11-08, C3: amcl_pose 116 deg, tf 107 deg).
    rclpy.init(args=['--ros-args', '-r', '/tf:=/lab/tf', '-r', '/tf_static:=/lab/tf_static',
                     '-r', '/clock:=/lab/clock', '-p', 'use_sim_time:=true'])
    n = rclpy.create_node('lab_localization_check', enable_rosout=False)
    from tf2_ros import Buffer, TransformListener
    tfbuf = Buffer()
    TransformListener(tfbuf, n)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    g = {'poses': []}
    n.create_subscription(OccupancyGrid, '/lab/map', lambda m: g.__setitem__('map', m), latched)
    # AMCL publishes amcl_pose latched (transient local) and only when its
    # filter updates -- a stationary robot gets ONE message. Subscribe latched
    # or a check started after that message never sees a pose.
    on_pose = lambda m: (g.__setitem__('amcl', m), g['poses'].append((time.time(), m)))
    n.create_subscription(PoseWithCovarianceStamped, '/lab/amcl_pose', on_pose, latched)
    # slam_toolbox's localizer (localizer:=slam) publishes its pose volatile, not latched
    n.create_subscription(PoseWithCovarianceStamped, '/lab/amcl_pose', on_pose, 10)
    n.create_subscription(LaserScan, '/scan_raw', lambda m: g.__setitem__('scan', m), 10)
    st = {}

    def on_static(msg):
        for t in msg.transforms:
            st[(t.header.frame_id.lstrip('/'), t.child_frame_id.lstrip('/'))] = t.transform
    n.create_subscription(TFMessage, '/lab/tf_static', on_static, QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))

    t0 = time.time()
    while time.time() - t0 < 30 and not all(k in g for k in ('map', 'amcl', 'scan')):
        rclpy.spin_once(n, timeout_sec=0.2)
    if 'amcl' not in g and 'map' in g and 'scan' in g:
        # A stationary scan-matching localizer may publish no pose for a while;
        # the live TF below is what gets scored, so fall back to a dummy.
        g['amcl'] = PoseWithCovarianceStamped()
        g['amcl'].pose.covariance = [float('nan')] * 36
        print(' (no pose message yet -- scoring the live TF only; std dev unknown)')
    for k in ('map', 'amcl', 'scan'):
        if k not in g:
            raise SystemExit(f'no {k} received in 30 s -- is hardware_nav.launch.py running (mode:=nav) in a lab shell?')
    if args.watch > 0:
        t1 = time.time()
        while time.time() - t1 < args.watch:
            rclpy.spin_once(n, timeout_sec=0.2)

    m, a, s = g['map'], g['amcl'], g['scan']
    i = m.info
    p = a.pose.pose
    pose_src = 'AMCL message'
    try:
        from rclpy.time import Time
        tf, t_end = None, time.time() + 8
        while tf is None:
            rclpy.spin_once(n, timeout_sec=0.1)
            try:
                tf = tfbuf.lookup_transform('map', 'base_footprint', Time())
            except Exception:
                if time.time() > t_end:
                    raise
        from geometry_msgs.msg import Pose
        p = Pose()
        p.position.x, p.position.y = tf.transform.translation.x, tf.transform.translation.y
        p.orientation = tf.transform.rotation
        pose_src = 'live map->base_footprint (what Nav2 uses)'
    except Exception as e:
        print(f' (no live map->base_footprint TF: {type(e).__name__}; using the AMCL message)')
    yaw = yaw_of(p.orientation)
    cov = a.pose.covariance

    # laser mount offset from the robot's own static TF (base_footprint->...->laser), else TIAGo default
    lx0, ly0 = 0.202, 0.0
    try:
        chain, frame = [], s.header.frame_id.lstrip('/')
        parent_of = {c: (pp, tf) for (pp, c), tf in st.items()}
        while frame in parent_of and frame != 'base_footprint':
            pp, tf = parent_of[frame]
            chain.append(tf)
            frame = pp
        if frame == 'base_footprint':
            lx0 = sum(tf.translation.x for tf in chain)
            ly0 = sum(tf.translation.y for tf in chain)
    except Exception:
        pass

    occ = np.array(m.data).reshape(i.height, i.width) >= 65
    dist = distance_transform_edt(~occ) * i.resolution
    d = []
    for k, r in enumerate(s.ranges):
        if not (math.isfinite(r) and s.range_min < r < s.range_max and r > 0.18):
            continue
        ang = s.angle_min + k * s.angle_increment
        bx, by = lx0 + r * math.cos(ang), ly0 + r * math.sin(ang)
        x = p.position.x + bx * math.cos(yaw) - by * math.sin(yaw)
        y = p.position.y + bx * math.sin(yaw) + by * math.cos(yaw)
        cx = int((x - i.origin.position.x) / i.resolution)
        cy = int((y - i.origin.position.y) / i.resolution)
        d.append(dist[cy, cx] if 0 <= cx < i.width and 0 <= cy < i.height else 9.9)
    d = np.array(d)

    print('\n' + '=' * 60 + '\n LOCALIZATION CHECK (G1, read-only)\n' + '=' * 60)
    ap_ = a.pose.pose
    print(f' pose           : x={p.position.x:.3f} y={p.position.y:.3f} yaw={math.degrees(yaw):.1f} deg  [{pose_src}]')
    print(f' AMCL message   : x={ap_.position.x:.3f} y={ap_.position.y:.3f} yaw={math.degrees(yaw_of(ap_.orientation)):.1f} deg (last filter update)')
    print(f' AMCL std dev   : x {math.sqrt(max(cov[0], 0)):.3f} m, y {math.sqrt(max(cov[7], 0)):.3f} m, '
          f'yaw {math.degrees(math.sqrt(max(cov[35], 0))):.1f} deg')
    robust = None
    if len(d):
        within10, within25, med = 100 * np.mean(d < 0.10), 100 * np.mean(d < 0.25), float(np.median(d))
        print(f' laser vs map   : {within10:.0f}% of {len(d)} hits within 0.10 m of a wall, '
              f'{within25:.0f}% within 0.25 m, median miss {med:.2f} m  (all beams)')
        # Clutter-robust score (align_score.py, 2026-11-19): beams stopped short by
        # things not in the map (desks, people) are left out; beams that pass where
        # the map has a wall count against the pose. This decides the READ below.
        try:
            import sys as _sys
            _sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
            from align_score import MapScorer
            lxw = p.position.x + lx0 * math.cos(yaw) - ly0 * math.sin(yaw)
            lyw = p.position.y + lx0 * math.sin(yaw) + ly0 * math.cos(yaw)
            robust = MapScorer.from_grid_msg(m).score(lxw, lyw, yaw, s.ranges, s.angle_min, s.angle_increment)
            print(f" laser vs map, clutter left out: {robust['score']:.0f}% "
                  f"({robust['match']} on walls, {robust['long']} through walls, {robust['short']} on clutter)")
        except Exception as e:
            print(f' (clutter-robust score unavailable: {e})')
    wps = yaml.safe_load(open(args.waypoints))['waypoints']
    if args.point in wps:
        w = wps[args.point]
        dd = math.hypot(p.position.x - w['x'], p.position.y - w['y'])
        dy = math.degrees((yaw - w['yaw'] + math.pi) % (2 * math.pi) - math.pi)
        print(f" vs {args.point:<11}: {dd:.3f} m away, heading off by {dy:.1f} deg "
              f"(recorded {w['x']:.3f}, {w['y']:.3f})")
    if args.watch > 0 and len(g['poses']) > 1:
        xs = [(q.pose.pose.position.x, q.pose.pose.position.y) for _, q in g['poses']]
        jump = max(math.hypot(x2 - x1, y2 - y1) for (x1, y1), (x2, y2) in zip(xs, xs[1:]))
        print(f' over {args.watch:.0f} s     : {len(xs)} AMCL updates, largest jump {jump:.3f} m')
    print('-' * 60)
    if len(d):
        score_ok = (robust['score'] >= 65) if robust and not math.isnan(robust['score']) else within10 >= 60
        ok = score_ok and (math.isnan(cov[0]) or (math.sqrt(max(cov[0], 0)) < 0.15 and math.sqrt(max(cov[7], 0)) < 0.15))
        print(' READ: ' + ('localized well -- laser lines up with the map.' if ok else
                           'NOT well localized -- do not move autonomously. Set the pose in RViz '
                           '(2D Pose Estimate) and re-check.'))
    print()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
