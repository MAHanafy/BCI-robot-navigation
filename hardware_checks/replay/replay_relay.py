#!/usr/bin/env python3
"""Replay helper: bag /bag/tf (minus map->odom), /bag/tf_static, /bag/scan
(stamp shifted by --offset s) -> /r/tf, /r/tf_static, /r/scan."""
import sys, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import LaserScan
off = int(float(sys.argv[1]) * 1e9)
rclpy.init(); n = rclpy.create_node('replay_relay')
lat = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
ptf = n.create_publisher(TFMessage, '/r/tf', 100); pst = n.create_publisher(TFMessage, '/r/tf_static', lat)
psc = n.create_publisher(LaserScan, '/r/scan', 10)
static = {}
def tf(m):
    k = [t for t in m.transforms if not (t.child_frame_id.lstrip('/') == 'odom' or t.header.frame_id.lstrip('/') == 'map')]
    if k: ptf.publish(TFMessage(transforms=k))
def st(m):
    for t in m.transforms: static[t.child_frame_id] = t
    pst.publish(TFMessage(transforms=list(static.values())))
def sc(m):
    t = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec + off
    m.header.stamp.sec, m.header.stamp.nanosec = divmod(t, 1_000_000_000); psc.publish(m)
n.create_subscription(TFMessage, '/bag/tf', tf, 100)
n.create_subscription(TFMessage, '/bag/tf_static', st, QoSProfile(depth=10))
n.create_subscription(LaserScan, '/bag/scan', sc, 10)
rclpy.spin(n)
