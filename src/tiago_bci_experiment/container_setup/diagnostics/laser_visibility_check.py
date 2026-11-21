#!/usr/bin/env python3
"""
laser_visibility_check.py -- is there enough geometry in laser range for
AMCL to localize against, at the robot's CURRENT pose?

WHY THIS EXISTS
---------------
Every reliability result for six_corner_maze_map was measured in a
simulated room whose four walls sit exactly at the maze boundary, so the
laser always had structure within ~7m. The physical deployment (2026-09)
is an open, taped-off 250in x 350in area inside a much larger room: the
maze's "walls" do not physically exist, and the nearest real geometry is
however far the big room's walls happen to be beyond the taped area.

The simulated base laser reports range_max = 10.0m over a 220-degree
forward arc (angle +/-1.9199 rad) -- it is BLIND BEHIND THE ROBOT. If the
big room's walls sit beyond that range in some directions, the robot sees
nothing there, which is exactly the condition that caused this project's
worst failure: a world-file bug silently loaded an EMPTY Gazebo world,
626 of 666 beams read `inf`, AMCL diverged to total loss, and every
"reliability" conclusion drawn during that period had to be thrown out
(see docs/protocols/phase_test_protocols.md's 2026-09-15 CORRECTION).

That bug was caught by counting inf beams. This script makes that same
count a deliberate pre-flight check instead of an accident.

USAGE
-----
Park the robot at a pose you care about, then:

    python3 laser_visibility_check.py                 # one shot, current pose
    python3 laser_visibility_check.py --samples 10    # average over 10 scans
    python3 laser_visibility_check.py --topic /scan   # non-default topic

Run it at several poses across the maze -- at minimum START, the midpoint
of each long corridor leg, and GOAL. The worst pose is the one that
matters, not the average.

INTERPRETING THE RESULT
-----------------------
The headline number is the percentage of beams returning a real distance
rather than inf/out-of-range. There is no universal threshold, but from
this project's own history: ~94% inf (626/666) was total localization
collapse. A pose where a large share of the forward arc sees nothing is a
pose where AMCL is running on very little.

Also watch the per-sector breakdown. A high overall return rate that is
entirely concentrated in one sector means the robot is well-constrained
along one axis and poorly constrained along the other -- the classic
setup for drifting sideways down a corridor while covariance still looks
acceptable.
"""
import argparse
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


SECTORS = [
    ("right",       -110.0, -66.0),
    ("front-right",  -66.0, -22.0),
    ("front",        -22.0,  22.0),
    ("front-left",    22.0,  66.0),
    ("left",          66.0, 110.0),
]


class LaserVisibilityCheck(Node):
    def __init__(self, topic, samples):
        super().__init__("laser_visibility_check")
        self.samples_wanted = samples
        self.scans = []
        self.create_subscription(
            LaserScan, topic, self._on_scan, qos_profile_sensor_data
        )
        self.get_logger().info(f"Listening on {topic} for {samples} scan(s)...")

    def _on_scan(self, msg):
        if len(self.scans) < self.samples_wanted:
            self.scans.append(msg)

    def done(self):
        return len(self.scans) >= self.samples_wanted


def classify(scan):
    """Split one scan's beams into valid / invalid, and bucket by sector.

    A beam counts as valid only if it is finite AND inside the sensor's
    own declared [range_min, range_max]. Drivers differ in how they report
    a no-return: inf, NaN, 0.0, or range_max+epsilon all show up in the
    wild, so check the value rather than trusting any single convention.
    """
    valid = 0
    total = 0
    per_sector = {name: [0, 0] for name, _, _ in SECTORS}  # [valid, total]
    ranges_seen = []

    for i, r in enumerate(scan.ranges):
        angle_deg = math.degrees(scan.angle_min + i * scan.angle_increment)
        total += 1

        ok = (
            r is not None
            and not math.isnan(r)
            and not math.isinf(r)
            and scan.range_min <= r <= scan.range_max
        )
        if ok:
            valid += 1
            ranges_seen.append(r)

        for name, lo, hi in SECTORS:
            if lo <= angle_deg < hi:
                per_sector[name][1] += 1
                if ok:
                    per_sector[name][0] += 1
                break

    return valid, total, per_sector, ranges_seen


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--topic", default="/scan_raw", help="LaserScan topic (default: /scan_raw)")
    ap.add_argument("--samples", type=int, default=5, help="scans to average (default: 5)")
    args = ap.parse_args()

    rclpy.init()
    node = LaserVisibilityCheck(args.topic, args.samples)

    try:
        timeout = 15.0
        waited = 0.0
        while rclpy.ok() and not node.done() and waited < timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
            waited += 0.2

        if not node.scans:
            print(f"\nFAILED: no scans received on {args.topic} within {timeout:.0f}s.")
            print("Check the topic name (`ros2 topic list | grep scan`) and that the laser is publishing.")
            return 1

        agg_valid = agg_total = 0
        agg_sector = {name: [0, 0] for name, _, _ in SECTORS}
        all_ranges = []
        scan0 = node.scans[0]

        for scan in node.scans:
            v, t, sec, rng = classify(scan)
            agg_valid += v
            agg_total += t
            all_ranges.extend(rng)
            for name in agg_sector:
                agg_sector[name][0] += sec[name][0]
                agg_sector[name][1] += sec[name][1]

        pct = 100.0 * agg_valid / agg_total if agg_total else 0.0

        print("\n" + "=" * 58)
        print(" LASER VISIBILITY CHECK")
        print("=" * 58)
        print(f" topic          : {args.topic}")
        print(f" scans averaged : {len(node.scans)}")
        print(f" beams/scan     : {len(scan0.ranges)}")
        print(f" sensor range   : {scan0.range_min:.2f} - {scan0.range_max:.2f} m")
        print(f" field of view  : {math.degrees(scan0.angle_min):.0f} to "
              f"{math.degrees(scan0.angle_max):.0f} deg")
        print("-" * 58)
        print(f" BEAMS RETURNING A REAL DISTANCE : {pct:.1f}%  "
              f"({agg_valid}/{agg_total})")
        print(f" beams seeing nothing            : {100.0 - pct:.1f}%")

        if all_ranges:
            all_ranges.sort()
            mid = all_ranges[len(all_ranges) // 2]
            print(f" nearest / median / farthest     : "
                  f"{all_ranges[0]:.2f} / {mid:.2f} / {all_ranges[-1]:.2f} m")

        print("-" * 58)
        print(" by sector (robot-relative):")
        for name, _, _ in SECTORS:
            v, t = agg_sector[name]
            sp = 100.0 * v / t if t else 0.0
            bar = "#" * int(round(sp / 5.0))
            print(f"   {name:<12} {sp:5.1f}%  {bar}")
        print("=" * 58)

        # Deliberately descriptive, not a pass/fail verdict: the honest
        # threshold for "enough" depends on the room's geometry, and this
        # project has already been burned once by trusting a summary
        # number over looking at the actual data.
        if pct < 25.0:
            print(" READ: Very little geometry in range. This is close to the")
            print(" empty-world condition that collapsed localization in sim.")
            print(" Do not proceed to trials from poses like this.")
        elif pct < 50.0:
            print(" READ: Sparse. AMCL may hold, but verify covariance while")
            print(" driving before trusting it, and check the sector spread.")
        else:
            print(" READ: Healthy return rate. Still confirm the sector spread")
            print(" is not concentrated on a single axis.")
        print()
        return 0

    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
