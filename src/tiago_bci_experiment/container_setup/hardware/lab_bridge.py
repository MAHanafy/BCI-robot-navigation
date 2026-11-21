#!/usr/bin/env python3
"""
lab_bridge.py -- the ONLY program of ours that joins the robot's ROS
network. Everything else we run lives on a private network that exists
only inside this machine, and this bridge carries a handful of topics
between the two.

WHY TWO NETWORKS (first real sessions, 2026-11-07)
--------------------------------------------------
1. The robot runs its own AMCL + Nav2, which we may not stop. Its AMCL is
   mislocalized in the maze room, and it publishes map -> odom on /tf.
2. Its clock is ~50 h behind real time, so this machine's clock can't be
   used with robot-stamped data.
3. **Every ROS process that joins the robot's DDS domain exchanges discovery
   and keep-alive traffic with all ~130 robot processes.** With only the
   mapping stack running (bridge + slam_toolbox + RViz), this machine sent
   ~1,400 packets/s and the Wi-Fi round trip went from ~3 ms to ~170 ms. In
   the worst run the bridge received no robot data at all in 40 s. Pausing
   our processes brought it straight back to ~3 ms.

So:
  robot domain (default 42, Wi-Fi)      lab domain (default 77, loopback only)
  ---------------------------------     --------------------------------------
  /tf  (minus map->odom)   ----------->  /lab/tf
  /tf_static               ----------->  /lab/tf_static   (latched set)
  message stamps           ----------->  /lab/clock       (robot time)
  /scan_raw                ----------->  /scan_raw
  /mobile_base_controller/odom ------->  /mobile_base_controller/odom
  /robot_description       ----------->  /robot_description (latched)
  /cmd_vel  <---- speed clamp ---------  /lab/cmd_vel

The robot sees exactly one extra participant: this one.

LASER TIME OFFSET (2026-11-07)
------------------------------
The robot stamps /scan_raw ~60 ms AFTER the scan was actually taken
(relative to odometry). Measured two ways: scans arrive ~63 ms ahead of the
matching odom->base TF; and in a recorded turn test, laser-measured rotation
lines up best with wheel odometry when scan stamps are shifted by -60 ms
(rms mismatch 1.61 deg vs 2.11 deg unshifted; flat minimum -80..-40 ms). At
1 rad/s that's ~3.4 deg of heading error per scan taken mid-turn, which
dragged AMCL off after every turn in the first G1 drives. The bridge shifts
scan stamps by scan_time_offset (default -0.060 s) as it relays them; the
robot is untouched.

CLOCK
-----
/lab/clock = newest stamp seen on robot /tf or odometry, never
decreasing. It trails the robot's true time by one Wi-Fi latency, so robot
data never looks like it comes from the future. If robot data stops, the
clock stops, our controllers stop, and twist_mux's 0.5 s timeout stops the
base.

DDS CONFIG
----------
One process, two DDS domains: CYCLONEDDS_URI must carry a <Domain> section
for each (launch/hardware_nav.launch.py builds it: the robot domain from
PAL's own robot-connection builder, the lab domain from PAL's loopback-only
dev config).

Usage (normally started by hardware_nav.launch.py):
    lab_bridge.py --robot-domain 42 --lab-domain 77 --ros-args -p max_linear:=0.30 ...
"""
import argparse
import sys
import threading

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy, qos_profile_sensor_data)
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

RELIABLE = lambda depth: QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)
LATCHED_IN = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                        durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST)


DROP_WHEEL_ODOM_TF = False   # --drop-wheel-odom-tf: laser_odom_node.py publishes odom->base_footprint


def _drop(t):
    if t.child_frame_id.lstrip('/') == 'odom' or t.header.frame_id.lstrip('/') == 'map':
        return True
    # 2026-11-20: the wheels slip on the lab mat; with laser odometry the robot's own
    # (wheel) odom->base_footprint must not reach the lab TF tree as a second source.
    return DROP_WHEEL_ODOM_TF and t.header.frame_id.lstrip('/') == 'odom' \
        and t.child_frame_id.lstrip('/') == 'base_footprint'


def _ns(t: Time):
    return t.sec * 1_000_000_000 + t.nanosec


class Bridge:
    def __init__(self, robot_ctx, lab_ctx):
        # Lab side: parameters + everything our stack talks to.
        self.lab = Node('lab_bridge', context=lab_ctx)
        L = self.lab
        L.declare_parameter('ns', 'lab')
        L.declare_parameter('max_linear', 0.30)
        L.declare_parameter('max_angular', 1.20)
        L.declare_parameter('scan_topic', '/scan_raw')
        L.declare_parameter('odom_topic', '/mobile_base_controller/odom')
        L.declare_parameter('scan_time_offset', -0.060)   # s, added to scan stamps; see docstring
        ns = '/' + L.get_parameter('ns').value.strip('/')
        self.max_lin = float(L.get_parameter('max_linear').value)
        self.max_ang = float(L.get_parameter('max_angular').value)
        scan_t = L.get_parameter('scan_topic').value
        odom_t = L.get_parameter('odom_topic').value
        self.scan_off_ns = int(round(float(L.get_parameter('scan_time_offset').value) * 1e9))

        # Robot side: as quiet as possible.
        self.robot = Node('lab_bridge_robot_side', context=robot_ctx,
                          enable_rosout=False, start_parameter_services=False)
        R = self.robot

        self.pub_tf = L.create_publisher(TFMessage, f'{ns}/tf', RELIABLE(100))
        self.pub_static = L.create_publisher(TFMessage, f'{ns}/tf_static', LATCHED)
        self.pub_clock = L.create_publisher(Clock, f'{ns}/clock', RELIABLE(10))
        self.pub_scan = L.create_publisher(LaserScan, scan_t, RELIABLE(10))
        self.pub_odom = L.create_publisher(Odometry, odom_t, RELIABLE(10))
        self.pub_desc = L.create_publisher(String, '/robot_description', LATCHED)
        self.pub_cmd = R.create_publisher(Twist, '/cmd_vel', RELIABLE(10))

        R.create_subscription(TFMessage, '/tf', self._on_tf, RELIABLE(100))
        R.create_subscription(TFMessage, '/tf_static', self._on_tf_static, LATCHED_IN)
        R.create_subscription(LaserScan, scan_t, self._on_scan, qos_profile_sensor_data)
        R.create_subscription(Odometry, odom_t, self._on_odom, qos_profile_sensor_data)
        R.create_subscription(String, '/robot_description', self.pub_desc.publish, LATCHED)
        L.create_subscription(Twist, f'{ns}/cmd_vel', self._on_cmd, RELIABLE(10))

        self.lock = threading.Lock()
        self.static = {}
        self.clock_ns = 0
        self.n = dict(tf=0, dropped=0, scan=0, odom=0, cmd=0, clamped=0)
        L.create_timer(10.0, self._report)
        L.get_logger().info(
            f'lab_bridge up: robot {ns}/tf (map->odom dropped), tf_static, {scan_t}, {odom_t}, '
            f'robot_description -> lab domain (scan stamps {self.scan_off_ns / 1e6:+.0f} ms); '
            f'{ns}/clock = robot time; {ns}/cmd_vel -> robot /cmd_vel '
            f'clamped to {self.max_lin:.2f} m/s, {self.max_ang:.2f} rad/s')

    def _advance_clock(self, stamp: Time):
        t = _ns(stamp)
        with self.lock:
            if t <= self.clock_ns:
                return
            self.clock_ns = t
        msg = Clock()
        msg.clock.sec, msg.clock.nanosec = divmod(t, 1_000_000_000)
        self.pub_clock.publish(msg)

    def _on_tf(self, msg):
        keep = [t for t in msg.transforms if not _drop(t)]
        self.n['dropped'] += len(msg.transforms) - len(keep)
        if keep:
            self.n['tf'] += len(keep)
            self.pub_tf.publish(TFMessage(transforms=keep))
        if msg.transforms:   # the lab clock follows all robot TF, relayed or not
            self._advance_clock(max((t.header.stamp for t in msg.transforms), key=_ns))

    def _on_tf_static(self, msg):
        changed = False
        for t in msg.transforms:
            if _drop(t):
                continue
            prev = self.static.get(t.child_frame_id)
            if prev is None or prev.header.frame_id != t.header.frame_id or prev.transform != t.transform:
                self.static[t.child_frame_id] = t
                changed = True
        if changed:
            self.pub_static.publish(TFMessage(transforms=list(self.static.values())))

    def _on_scan(self, msg):
        self.n['scan'] += 1
        if self.scan_off_ns:
            t = _ns(msg.header.stamp) + self.scan_off_ns
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(t, 1_000_000_000)
        self.pub_scan.publish(msg)

    def _on_odom(self, msg):
        self.n['odom'] += 1
        self.pub_odom.publish(msg)
        self._advance_clock(msg.header.stamp)

    def _on_cmd(self, msg):
        out = Twist()
        out.linear.x = max(-self.max_lin, min(self.max_lin, msg.linear.x))
        out.angular.z = max(-self.max_ang, min(self.max_ang, msg.angular.z))
        if out.linear.x != msg.linear.x or out.angular.z != msg.angular.z:
            self.n['clamped'] += 1
        self.n['cmd'] += 1
        self.pub_cmd.publish(out)

    def _report(self):
        clk = f'{self.clock_ns / 1e9:.1f}' if self.clock_ns else 'NOT STARTED (no robot data yet)'
        n = self.n
        self.lab.get_logger().info(
            f"robot-time clock {clk} | tf relayed {n['tf']}, map->odom dropped {n['dropped']} | "
            f"scan {n['scan']} odom {n['odom']} | static frames {len(self.static)} | "
            f"cmd_vel forwarded {n['cmd']} (clamped {n['clamped']})")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--robot-domain', type=int, required=True)
    ap.add_argument('--lab-domain', type=int, required=True)
    ap.add_argument('--drop-wheel-odom-tf', action='store_true',
                    help="don't relay the robot's odom->base_footprint (laser odometry replaces it)")
    args, ros_args = ap.parse_known_args()
    global DROP_WHEEL_ODOM_TF
    DROP_WHEEL_ODOM_TF = args.drop_wheel_odom_tf
    if args.robot_domain == args.lab_domain:
        sys.exit('lab_bridge: robot and lab domains must differ')

    robot_ctx, lab_ctx = rclpy.Context(), rclpy.Context()
    rclpy.init(args=[], context=robot_ctx, domain_id=args.robot_domain)
    rclpy.init(args=[sys.argv[0]] + ros_args, context=lab_ctx, domain_id=args.lab_domain)
    b = Bridge(robot_ctx, lab_ctx)

    ex_r = SingleThreadedExecutor(context=robot_ctx)
    ex_r.add_node(b.robot)
    ex_l = SingleThreadedExecutor(context=lab_ctx)
    ex_l.add_node(b.lab)
    threading.Thread(target=ex_r.spin, daemon=True).start()
    try:
        ex_l.spin()
    except KeyboardInterrupt:
        pass
    finally:
        try:
            b.pub_cmd.publish(Twist())   # leave the robot stopped
        except Exception:
            pass
        for ctx in (lab_ctx, robot_ctx):
            try:
                rclpy.shutdown(context=ctx)
            except Exception:
                pass


if __name__ == '__main__':
    main()
