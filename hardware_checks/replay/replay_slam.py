#!/usr/bin/env python3
"""replay_slam.py -- replay a recorded session window (rosbag2 .db3) through a
fresh slam_toolbox localizer on a PRIVATE test domain, and score each scan the
way the guard does (align_score). Used by run_replay_slam.sh; no robot involved.

    replay_slam.py init DB T0                -> prints "x y yaw" (live estimate at T0)
    replay_slam.py play DB T0 T1 OUT.json MAP_YAML [--speed 1.0]

T0/T1 are bag (wall-clock) seconds. Publishes /tf (recorded TF minus map->odom),
/tf_static, /scan_raw and /clock (robot time from the TF stamps); listens for the
replay localizer's map->odom.
"""
import json
import math
import os
import sqlite3
import sys
import time

import numpy as np
import yaml

HW = '/home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware'
sys.path.insert(0, HW)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    x1, y1, t1 = a
    x2, y2, t2 = b
    return (x1 + math.cos(t1) * x2 - math.sin(t1) * y2, y1 + math.sin(t1) * x2 + math.cos(t1) * y2, t1 + t2)


def rows(db, t0, t1, topics):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    c = sqlite3.connect(db).cursor()
    tid = {n: i for i, n in c.execute('select id, name from topics')}
    types = {'/lab/tf': TFMessage, '/lab/tf_static': TFMessage, '/scan_raw': LaserScan}
    ids = {tid[t]: t for t in topics if t in tid}
    q = (f"select timestamp, topic_id, data from messages where topic_id in ({','.join(map(str, ids))}) "
         f"and timestamp between {int(t0 * 1e9)} and {int(t1 * 1e9)} order by timestamp")
    for ts, i, data in c.execute(q):
        yield ts / 1e9, ids[i], deserialize_message(data, types[ids[i]])


def tf2d(t):
    return (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))


def is_map_odom(t):
    return t.header.frame_id.lstrip('/') == 'map' and t.child_frame_id.lstrip('/') == 'odom'


def is_odom_base(t):
    return t.header.frame_id.lstrip('/') == 'odom' and t.child_frame_id.lstrip('/') == 'base_footprint'


def init(db, t0):
    mo = ob = None
    for _, _, m in rows(db, t0 - 5, t0 + 0.5, ['/lab/tf']):
        for t in m.transforms:
            if is_map_odom(t):
                mo = tf2d(t)
            elif is_odom_base(t):
                ob = tf2d(t)
    x, y, th = compose(mo, ob)
    print(f'{x:.4f} {y:.4f} {th:.4f}')


def load_map(map_yaml):
    from align_score import MapScorer
    from PIL import Image
    m = yaml.safe_load(open(map_yaml))
    img = np.array(Image.open(os.path.join(os.path.dirname(map_yaml), m['image'])).convert('L'), dtype=float)
    p = (255.0 - img) / 255.0 if not m.get('negate', 0) else img / 255.0
    return MapScorer(p > m.get('occupied_thresh', 0.65), m['resolution'], m['origin'][:2])


def play(db, t0, t1, out, map_yaml, speed=1.0):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from align_score import laser_pose
    ms = load_map(map_yaml)
    rclpy.init()
    n = rclpy.create_node('replay_player')
    lat = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ptf = n.create_publisher(TFMessage, '/tf', 100)
    pst = n.create_publisher(TFMessage, '/tf_static', lat)
    psc = n.create_publisher(LaserScan, '/scan_raw', 10)
    pck = n.create_publisher(Clock, '/clock', 10)
    st = {'mo': None, 'mo_log': [], 'ob': None}

    def on_tf(m):
        for t in m.transforms:
            if is_map_odom(t):
                p = tf2d(t)
                if st['mo'] is None or math.hypot(p[0] - st['mo'][0], p[1] - st['mo'][1]) > 0.005 \
                        or abs(p[2] - st['mo'][2]) > 0.002:
                    st['mo_log'].append((st['now'], p))
                st['mo'] = p
    n.create_subscription(TFMessage, '/tf', on_tf, 100)
    static = {}
    for _, _, m in rows(db, 0, t1, ['/lab/tf_static']):
        for t in m.transforms:
            static[t.child_frame_id] = t
    pst.publish(TFMessage(transforms=list(static.values())))
    msgs = list(rows(db, t0, t1, ['/lab/tf', '/scan_raw']))
    lo = None
    if os.environ.get('LASER_ODOM'):            # replace wheel odometry with laser odometry
        z = np.load(os.environ['LASER_ODOM'])
        lo = (z['t'], np.unwrap(z['laser'][:, 2]), z['laser'][:, 0], z['laser'][:, 1])
        print('using laser odometry from', os.environ['LASER_ODOM'], flush=True)

    def lo_at(stamp):
        t, th, x, y = lo
        return float(np.interp(stamp, t, x)), float(np.interp(stamp, t, y)), float(np.interp(stamp, t, th))
    print(f'{len(msgs)} messages, {t1 - t0:.0f} s', flush=True)
    time.sleep(1.0)
    wall0, last_clock, scored = time.time(), 0, []
    fz = [float(v) for v in os.environ['FREEZE'].split(',')] if os.environ.get('FREEZE') else None
    frz = {'on': False, 'run': 0, 'log': []}       # FREEZE=on%,off%: no scans to slam while clutter-dominated
    for k, (ts, topic, m) in enumerate(msgs):
        st['now'] = ts
        lag = (ts - t0) / speed - (time.time() - wall0)
        if lag > 0:
            time.sleep(lag)
        rclpy.spin_once(n, timeout_sec=0)
        if topic == '/lab/tf':
            keep = [t for t in m.transforms if not is_map_odom(t)]
            if lo is not None:
                for t in keep:
                    if is_odom_base(t):
                        x, y, th = lo_at(t.header.stamp.sec + t.header.stamp.nanosec * 1e-9)
                        t.transform.translation.x, t.transform.translation.y = x, y
                        t.transform.rotation.z, t.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
                        t.transform.rotation.x = t.transform.rotation.y = 0.0
            for t in keep:
                if is_odom_base(t):
                    st['ob'] = tf2d(t)
                s = t.header.stamp.sec * 10**9 + t.header.stamp.nanosec
                if s > last_clock:
                    last_clock = s
                    pck.publish(Clock(clock=t.header.stamp))
            if keep:
                ptf.publish(TFMessage(transforms=keep))
        else:
            if not frz['on']:
                psc.publish(m)
            if st['mo'] and st['ob'] and k % 3 == 0:   # score ~5 scans/s like the guard
                x, y, th = compose(st['mo'], st['ob'])
                lx, ly, lth = laser_pose(x, y, th)
                r = ms.score(lx, ly, lth, m.ranges, m.angle_min, m.angle_increment, range_min=m.range_min)
                if r['beams'] and not math.isnan(r['score']):
                    scored.append((ts, r['score'], x, y, th))
                    if fz:
                        sh = 100.0 * r['short'] / max(1, r['match'] + r['short'] + r['long'])
                        flip = (sh >= fz[0]) if not frz['on'] else (sh <= fz[1])
                        frz['run'] = frz['run'] + 1 if flip else 0
                        if frz['run'] >= 3:
                            frz['on'], frz['run'] = not frz['on'], 0
                            frz['log'].append((round(ts, 1), 'FREEZE' if frz['on'] else 'resume', round(sh)))
    for _ in range(20):
        rclpy.spin_once(n, timeout_sec=0.05)
    jumps = []
    for (ta, a), (tb, b) in zip(st['mo_log'], st['mo_log'][1:]):
        d = math.hypot(b[0] - a[0], b[1] - a[1])
        dth = math.degrees(math.atan2(math.sin(b[2] - a[2]), math.cos(b[2] - a[2])))
        if d > 0.3 or abs(dth) > 5:
            jumps.append((round(tb, 1), round(d, 2), round(dth, 1)))
    sc = np.array([s[1] for s in scored]) if scored else np.array([np.nan])
    res = dict(t0=t0, t1=t1, scans_scored=len(scored), jumps=jumps, freeze=frz['log'],
               align_min=float(np.nanmin(sc)), align_p10=float(np.nanpercentile(sc, 10)),
               align_median=float(np.nanmedian(sc)), share_below_50=float(np.mean(sc < 50)),
               final_pose=scored[-1][2:] if scored else None,
               trace=[(round(s[0], 1), round(s[1]), round(s[2], 2), round(s[3], 2), round(math.degrees(s[4]), 1))
                      for s in scored[::5]])
    json.dump(res, open(out, 'w'))
    print(json.dumps({k: v for k, v in res.items() if k != 'trace'}))
    print('mo_log', [(round(a, 1), [round(v, 3) for v in b]) for a, b in st['mo_log']][-12:])


if __name__ == '__main__':
    if sys.argv[1] == 'init':
        init(sys.argv[2], float(sys.argv[3]))
    else:
        sp = float(sys.argv[sys.argv.index('--speed') + 1]) if '--speed' in sys.argv else 1.0
        play(sys.argv[2], float(sys.argv[3]), float(sys.argv[4]), sys.argv[5], sys.argv[6], sp)
