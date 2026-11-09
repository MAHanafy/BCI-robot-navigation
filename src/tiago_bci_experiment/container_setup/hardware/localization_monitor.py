#!/usr/bin/env python3
"""
localization_monitor.py -- live, once a second: how well the laser lines up
with the saved map at the pose our localization currently believes
(map -> base_footprint on the private /lab/tf), plus speed and AMCL
uncertainty. Use while driving by hand to see exactly WHEN localization
degrades (straight driving vs turning). Read-only, lab network only.

    python3 localization_monitor.py            # Ctrl-C to stop
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init(args=['--ros-args', '-r', '/tf:=/lab/tf', '-r', '/tf_static:=/lab/tf_static',
                     '-r', '/clock:=/lab/clock', '-p', 'use_sim_time:=true'])
    n = rclpy.create_node('lab_localization_monitor', enable_rosout=False)
    buf = Buffer()
    TransformListener(buf, n)
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    g = {'cov': (float('nan'), float('nan'), float('nan')), 'v': 0.0, 'w': 0.0, 'amcl_n': 0}

    def on_map(m):
        i = m.info
        occ = np.array(m.data).reshape(i.height, i.width) >= 65
        g['map'] = (i, distance_transform_edt(~occ) * i.resolution)

    def on_amcl(m):
        c = m.pose.covariance
        g['cov'] = (math.sqrt(max(c[0], 0)), math.sqrt(max(c[7], 0)), math.degrees(math.sqrt(max(c[35], 0))))
        g['amcl_n'] += 1

    def on_odom(m):
        g['v'], g['w'] = m.twist.twist.linear.x, m.twist.twist.angular.z

    n.create_subscription(OccupancyGrid, '/lab/map', on_map, latched)
    n.create_subscription(PoseWithCovarianceStamped, '/lab/amcl_pose', on_amcl, latched)
    n.create_subscription(PoseWithCovarianceStamped, '/lab/amcl_pose', on_amcl, 10)  # slam_toolbox localizer: volatile
    n.create_subscription(Odometry, '/mobile_base_controller/odom', on_odom, 10)
    n.create_subscription(LaserScan, '/scan_raw', lambda s: g.__setitem__('scan', s), 10)

    print(' time   x       y       yaw    | v m/s  w rad/s | hits<10cm  <25cm  median | AMCL sd x/y m, yaw deg  updates')
    t0, last = time.time(), 0.0
    while rclpy.ok():
        rclpy.spin_once(n, timeout_sec=0.05)
        if time.time() - last < 1.0 or 'map' not in g or 'scan' not in g:
            continue
        last = time.time()
        s = g['scan']
        try:
            tf = buf.lookup_transform('map', s.header.frame_id, Time.from_msg(s.header.stamp),
                                      timeout=Duration(seconds=0.2))
        except Exception as e:
            print(f'{time.time() - t0:5.0f}  (no map->laser transform yet: {type(e).__name__})')
            continue
        i, dist = g['map']
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        yaw = yaw_of(tf.transform.rotation)
        d = []
        for k, r in enumerate(s.ranges):
            if not (math.isfinite(r) and s.range_min < r < s.range_max and r > 0.18):
                continue
            a = yaw + s.angle_min + k * s.angle_increment
            cx = int((tx + r * math.cos(a) - i.origin.position.x) / i.resolution)
            cy = int((ty + r * math.sin(a) - i.origin.position.y) / i.resolution)
            d.append(dist[cy, cx] if 0 <= cx < i.width and 0 <= cy < i.height else 9.9)
        d = np.array(d)
        sx, sy, syaw = g['cov']
        print(f'{time.time() - t0:5.0f}  {tx:6.2f}  {ty:6.2f}  {math.degrees(yaw):6.1f} | '
              f'{g["v"]:5.2f}  {g["w"]:6.2f}  | {100 * np.mean(d < 0.10):5.0f}%   {100 * np.mean(d < 0.25):4.0f}%  '
              f'{np.median(d):5.2f} | {sx:.2f}/{sy:.2f}, {syaw:4.1f}      {g["amcl_n"]}', flush=True)


if __name__ == '__main__':
    main()
