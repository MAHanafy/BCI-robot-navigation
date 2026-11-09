#!/usr/bin/env python3
"""Replay scorer: once per second of bag time, % of laser hits within 0.10 m
of a wall at the pose AMCL believes (map->laser from /r/tf), plus robot turn
rate. Writes CSV to argv[1]."""
import sys, math, time, numpy as np, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from rclpy.duration import Duration
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from scipy.ndimage import distance_transform_edt
rclpy.init(args=['--ros-args', '-r', '/tf:=/r/tf', '-r', '/tf_static:=/r/tf_static', '-r', '/clock:=/lab/clock', '-p', 'use_sim_time:=true'])
n = rclpy.create_node("replay_score"); buf = Buffer(); TransformListener(buf, n, spin_thread=True)  # own thread: lookups below block the main loop
g = {'w': 0.0}; out = open(sys.argv[1], 'w'); out.write('bag_t,turn_rate,hits10,hits25\n')
def on_map(m):
    i = m.info; occ = np.array(m.data).reshape(i.height, i.width) >= 65
    g['map'] = (i, distance_transform_edt(~occ) * i.resolution)
n.create_subscription(OccupancyGrid, '/r/map', on_map, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
n.create_subscription(Odometry, '/mobile_base_controller/odom', lambda m: g.__setitem__('w', m.twist.twist.angular.z), 10)
n.create_subscription(LaserScan, '/r/scan', lambda s: g.__setitem__('scan', s), 10)
t0, last = None, -1.0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.02)
    if 'map' not in g or 'scan' not in g:
        if time.time() - g.setdefault('t_wait', time.time()) > 15 and not g.get('warned'):
            g['warned'] = 1; print(f"waiting: map={'map' in g} scan={'scan' in g}", flush=True)
        continue
    s = g['scan']; ts = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
    t0 = t0 or ts
    if ts - t0 - last < 1.0: continue
    try: tf = buf.lookup_transform('map', s.header.frame_id, Time.from_msg(s.header.stamp), timeout=Duration(seconds=0.3))
    except Exception as e:
        g['fail'] = g.get('fail', 0) + 1
        if g['fail'] in (1, 10, 100): print(f'lookup fail #{g["fail"]}: {type(e).__name__}: {str(e)[:160]}', flush=True)
        continue
    last = ts - t0; i, dist = g['map']
    tx, ty = tf.transform.translation.x, tf.transform.translation.y; q = tf.transform.rotation
    yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)); d = []
    for k, r in enumerate(s.ranges):
        if not (math.isfinite(r) and s.range_min < r < s.range_max and r > 0.18): continue
        a = yaw + s.angle_min + k * s.angle_increment
        cx = int((tx + r*math.cos(a) - i.origin.position.x) / i.resolution); cy = int((ty + r*math.sin(a) - i.origin.position.y) / i.resolution)
        d.append(dist[cy, cx] if 0 <= cx < i.width and 0 <= cy < i.height else 9.9)
    d = np.array(d); out.write(f'{last:.1f},{g["w"]:.2f},{100*np.mean(d<0.10):.1f},{100*np.mean(d<0.25):.1f}\n'); out.flush()
