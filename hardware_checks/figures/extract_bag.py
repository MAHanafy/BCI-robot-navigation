#!/usr/bin/env python3
"""extract_bag.py -- read a recorded robot run (rosbag2) and write the robot's
path in the map frame, the coordinator states, and a few laser scans + Nav2
plans for figures. Read-only; runs in the lab container (rosbag2_py).

    python3 extract_bag.py <bag_dir> <out.npz>

Path = map->odom (our localizer, /lab/tf) composed with odom->base_footprint
(robot odometry, /lab/tf), sampled at ~10 Hz on bag receive time.
"""
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    ax, ay, at = a
    bx, by, bt = b
    return ax + math.cos(at) * bx - math.sin(at) * by, ay + math.sin(at) * bx + math.cos(at) * by, at + bt


bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
       rosbag2_py.ConverterOptions('cdr', 'cdr'))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
want = ['/lab/tf', '/experiment/state', '/scan_raw', '/lab/plan']
r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in want if t in types]))
cls = {t: get_message(types[t]) for t in want if t in types}

map_odom = odom_base = None
path, states, scans, plans, corr = [], [], [], [], []
last_t = last_scan_t = 0.0
while r.has_next():
    topic, data, t_ns = r.read_next()
    t = t_ns * 1e-9
    msg = deserialize_message(data, cls[topic])
    if topic == '/lab/tf':
        for tr in msg.transforms:
            p, q = tr.transform.translation, tr.transform.rotation
            v = (p.x, p.y, yaw_of(q))
            if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                if map_odom is None or abs(v[0] - map_odom[0]) + abs(v[1] - map_odom[1]) + abs(v[2] - map_odom[2]) > 1e-4:
                    corr.append((t, *v))     # localizer correction (map->odom changed)
                map_odom = v
            elif tr.header.frame_id == 'odom' and tr.child_frame_id == 'base_footprint':
                odom_base = v
        if map_odom and odom_base and t - last_t >= 0.1:
            path.append((t, *compose(map_odom, odom_base)))
            last_t = t
    elif topic == '/experiment/state':
        states.append((t, msg.data.split(':')[0]))
    elif topic == '/scan_raw' and path and t - last_scan_t >= 1.0:
        scans.append((t, path[-1][1], path[-1][2], path[-1][3], msg.angle_min, msg.angle_increment,
                      np.array(msg.ranges, dtype=np.float32)))
        last_scan_t = t
    elif topic == '/lab/plan' and msg.poses:
        plans.append((t, np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses], dtype=np.float32)))

path = np.array(path)
np.savez_compressed(out, path=path, state_t=np.array([s[0] for s in states]),
                    state=np.array([s[1] for s in states]),
                    scan_meta=np.array([s[:6] for s in scans]),
                    scan_ranges=np.array([s[6] for s in scans], dtype=object),
                    plan_t=np.array([p[0] for p in plans]), plan_xy=np.array([p[1] for p in plans], dtype=object),
                    map_odom=np.array(corr))
print(f'{len(path)} poses over {path[-1, 0] - path[0, 0]:.0f} s, {len(states)} state changes, '
      f'{len(scans)} scans kept, {len(plans)} plans -> {out}')
