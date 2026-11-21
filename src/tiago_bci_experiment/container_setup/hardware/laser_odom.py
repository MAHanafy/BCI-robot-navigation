#!/usr/bin/env python3
"""laser_odom.py -- laser odometry (scan-to-keyframe ICP) for TIAGo on the lab mat.

Why (2026-11-20): on the lab's floor mat the base often slips or sticks, so wheel
odometry is wrong by up to 60 deg / 0.4 m within 2 s (and once reported an 18 s
drive while the robot stood still). The localizer trusts odometry between map
matches, so where the laser sees few walls it jumps. Scan-to-scan matching tracks
the real motion (checked against a brute-force search on the recordings).

Offline use (on a recording; container_setup/hardware/laser_odom.py):
    python3 laser_odom.py DB T0 T1 OUT.npz
writes stamps (robot time) and the laser-odometry pose (x, y, yaw) at each scan,
plus the wheel-odometry pose at the same stamps for comparison.

Method: ICP of each scan against the current keyframe, trying several starting
guesses (wheel-odometry motion, constant laser velocity, no motion) and keeping
the best fit; new keyframe after 0.15 m or 8 deg. Points beyond 8 m are dropped.
"""
import math
import sqlite3
import sys

import numpy as np
from scipy.spatial import cKDTree

LASER_X = 0.202          # base_footprint -> base_laser_link (m), as in align_score.py
MAX_R = 8.0
KF_DIST, KF_ANG = 0.15, math.radians(8)


def scan_points(ranges, angle_min, angle_inc, range_min=0.1):
    r = np.asarray(ranges, float)
    a = angle_min + angle_inc * np.arange(len(r))
    ok = np.isfinite(r) & (r > max(range_min, 0.1)) & (r < MAX_R)
    return np.c_[LASER_X + r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]   # base frame


def tf_apply(T, P):
    x, y, th = T
    c, s = math.cos(th), math.sin(th)
    return np.c_[c * P[:, 0] - s * P[:, 1] + x, s * P[:, 0] + c * P[:, 1] + y]


def compose(a, b):
    x1, y1, t1 = a
    x2, y2, t2 = b
    return (x1 + math.cos(t1) * x2 - math.sin(t1) * y2, y1 + math.sin(t1) * x2 + math.cos(t1) * y2,
            math.atan2(math.sin(t1 + t2), math.cos(t1 + t2)))


def inverse(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return (-c * x - s * y, s * x - c * y, -t)


def icp(tree, A, B, init, iters=25):
    """Pose of B's frame in A's frame (B points -> A frame). Returns (T, rmse, inlier share)."""
    T = init
    for k in range(iters):
        thr = 0.5 if k < 5 else (0.3 if k < 12 else 0.15)
        Bt = tf_apply(T, B)
        d, i = tree.query(Bt, distance_upper_bound=thr)
        m = np.isfinite(d)
        if m.sum() < 30:
            return T, 9.9, 0.0
        P, Q = B[m], A[i[m]]
        pc, qc = P.mean(0), Q.mean(0)
        H = (P - pc).T @ (Q - qc)
        th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
        c, s = math.cos(th), math.sin(th)
        t = qc - np.array([c * pc[0] - s * pc[1], s * pc[0] + c * pc[1]])
        newT = (float(t[0]), float(t[1]), th)
        if abs(newT[0] - T[0]) < 1e-4 and abs(newT[1] - T[1]) < 1e-4 and abs(newT[2] - T[2]) < 1e-5:
            T = newT
            break
        T = newT
    d, _ = tree.query(tf_apply(T, B), distance_upper_bound=0.15)
    m = np.isfinite(d)
    return T, (float(np.sqrt(np.mean(d[m] ** 2))) if m.any() else 9.9), float(m.mean())


class LaserOdom:
    def __init__(self):
        self.kf_pts = self.kf_tree = None
        self.kf_pose = (0.0, 0.0, 0.0)      # keyframe pose in laser-odom frame
        self.pose = (0.0, 0.0, 0.0)
        self.last_rel = (0.0, 0.0, 0.0)     # current scan in keyframe frame (last estimate)
        self.vel = (0.0, 0.0, 0.0)          # per second, in keyframe frame terms
        self.last_t = None
        self.wheel_kf = None                # wheel pose at keyframe time

    def update(self, t, pts, wheel):
        if self.kf_pts is None:
            self.kf_pts, self.kf_tree, self.wheel_kf, self.last_t = pts, cKDTree(pts), wheel, t
            return self.pose, 1.0
        dt = max(t - self.last_t, 1e-3)
        guesses = [compose(inverse(self.wheel_kf), wheel) if wheel else None,              # wheels
                   compose(self.last_rel, tuple(v * dt for v in self.vel)),               # const velocity
                   self.last_rel]                                                        # no motion
        best = None
        for g in guesses:
            if g is None:
                continue
            T, rmse, inl = icp(self.kf_tree, self.kf_pts, pts, g)
            score = inl - 2.0 * rmse
            if best is None or score > best[0]:
                best = (score, T, rmse, inl)
        _, T, rmse, inl = best
        if inl < 0.3:            # poor fit: fall back to the wheels for this step
            T = guesses[0] or self.last_rel
        d = compose(inverse(self.last_rel), T)
        self.vel = (d[0] / dt, d[1] / dt, d[2] / dt)
        self.last_rel, self.last_t = T, t
        self.pose = compose(self.kf_pose, T)
        if math.hypot(T[0], T[1]) > KF_DIST or abs(T[2]) > KF_ANG:
            self.kf_pose, self.kf_pts, self.kf_tree = self.pose, pts, cKDTree(pts)
            self.wheel_kf, self.last_rel = wheel, (0.0, 0.0, 0.0)
        return self.pose, inl


def main(db, t0, t1, out):
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    c = sqlite3.connect(db).cursor()
    tid = {n: i for i, n in c.execute('select id, name from topics')}

    def q(topic, typ):
        return [deserialize_message(d, typ) for (d,) in c.execute(
            'select data from messages where topic_id=? and timestamp between ? and ? order by timestamp',
            (tid[topic], int(t0 * 1e9), int(t1 * 1e9)))]
    yaw = lambda o: math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))
    od = q('/mobile_base_controller/odom', Odometry)
    ot = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in od])
    op = [(m.pose.pose.position.x, m.pose.pose.position.y, yaw(m.pose.pose.orientation)) for m in od]
    lo, rows = LaserOdom(), []
    for s in q('/scan_raw', LaserScan):
        t = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
        j = int(np.clip(np.searchsorted(ot, t), 0, len(ot) - 1))
        p, inl = lo.update(t, scan_points(s.ranges, s.angle_min, s.angle_increment, s.range_min), op[j])
        rows.append((t, *p, *op[j], inl))
    a = np.array(rows)
    np.savez(out, t=a[:, 0], laser=a[:, 1:4], wheel=a[:, 4:7], inlier=a[:, 7])
    w0 = a[0, 4:7]
    print(f'{len(a)} scans; inlier share median {np.median(a[:, 7]):.2f}, min {a[:, 7].min():.2f}; '
          f'heading change laser {math.degrees(np.unwrap(a[:, 3])[-1] - a[0, 3]):+.1f} deg, '
          f'wheels {math.degrees(np.unwrap(a[:, 6])[-1] - w0[2]):+.1f} deg')


if __name__ == '__main__':
    main(sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), sys.argv[4])
