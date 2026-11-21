#!/usr/bin/env python3
"""laser_odom_node.py -- (lab network only) odom->base_footprint from LASER odometry.

Why (2026-11-20): on the lab's floor mat the base slips and sticks; wheel odometry
was off by up to 60 deg / 0.4 m within 2 s (and once claimed an 18 s drive while
the robot stood still). Replaying the failed runs with laser odometry instead:
11 -> 1 localizer jumps, minimum alignment 17% -> 57%, and the robot ends at START
well localized. Started by hardware_nav.launch.py (odom_source:=laser) together
with lab_bridge --drop-wheel-odom-tf. Publishes only on the lab network.

Each scan is matched (ICP) against a keyframe, starting from several guesses
(wheel motion, constant velocity, no motion); between scans the pose is carried
forward with the wheel increments (<= ~70 ms), so TF stays at the odometry rate.
"""
import math
import os
import sys
import time
from collections import deque

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from laser_odom import LaserOdom, compose, inverse, scan_points  # noqa: E402


def stamp_s(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ns = os.environ.get('LAB_NS', 'lab')
    rclpy.init(args=['--ros-args', '-r', '__node:=laser_odom'])
    n = rclpy.create_node('laser_odom', namespace=ns)
    pub = n.create_publisher(TFMessage, f'/{ns}/tf', QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE))
    log = n.get_logger()
    lo = LaserOdom()
    st = {'wheel': deque(maxlen=200), 'L': (0.0, 0.0, 0.0), 'W': None, 'scans': 0, 'poor': 0,
          'last_log': time.time(), 'ms': 0.0}

    def publish(t_msg, pose):
        tr = TransformStamped()
        tr.header.stamp = t_msg
        tr.header.frame_id, tr.child_frame_id = 'odom', 'base_footprint'
        tr.transform.translation.x, tr.transform.translation.y = pose[0], pose[1]
        tr.transform.rotation.z, tr.transform.rotation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        pub.publish(TFMessage(transforms=[tr]))

    def on_odom(m):
        w = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        st['wheel'].append((stamp_s(m.header), w))
        if st['W'] is None:
            st['W'] = w
        # laser pose at the last scan + wheel motion since then
        publish(m.header.stamp, compose(st['L'], compose(inverse(st['W']), w)))

    def wheel_at(t):
        best = None
        for tw, w in reversed(st['wheel']):
            if best is None or abs(tw - t) < abs(best[0] - t):
                best = (tw, w)
            if tw < t - 0.1:
                break
        return best[1] if best else None

    def on_scan(s):
        t = stamp_s(s.header)
        w = wheel_at(t)
        if w is None:
            return
        t0 = time.time()
        pose, inl = lo.update(t, scan_points(s.ranges, s.angle_min, s.angle_increment, s.range_min), w)
        st['ms'] = max(st['ms'], (time.time() - t0) * 1000)
        st['L'], st['W'] = pose, w
        st['scans'] += 1
        st['poor'] += inl < 0.3
        if time.time() - st['last_log'] >= 10:
            log.info(f"laser odometry: {st['scans']} scans in 10 s, {st['poor']} poor fits (wheels used), "
                     f"slowest {st['ms']:.0f} ms; pose {pose[0]:+.2f} {pose[1]:+.2f} {math.degrees(pose[2]):+.0f} deg")
            st.update(scans=0, poor=0, ms=0.0, last_log=time.time())

    n.create_subscription(Odometry, '/mobile_base_controller/odom', on_odom, qos_profile_sensor_data)
    n.create_subscription(LaserScan, '/scan_raw', on_scan, qos_profile_sensor_data)
    log.info('laser odometry up: publishing odom->base_footprint on the lab TF (wheels only between scans)')
    rclpy.spin(n)


if __name__ == '__main__':
    main()
