#!/usr/bin/env python3
"""
Logs AMCL pose/covariance + odom velocity at ~5Hz during a trial, to
correlate WHEN/WHERE localization diverges with position and motion,
rather than guessing at parameters blind.
"""
import rclpy, time, csv
from rclpy.node import Node
from std_msgs.msg import String
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

rclpy.init()
node = Node("localization_diagnostic")
pub_cmd = node.create_publisher(String, "/experiment/cmd", 10)

state = [""]
amcl = [None]
odom = [None]
rows = []

def state_cb(msg):
    state[0] = msg.data

def amcl_cb(msg):
    amcl[0] = msg

def odom_cb(msg):
    odom[0] = msg

node.create_subscription(String, "/experiment/state", state_cb, 10)
node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", amcl_cb, 10)
node.create_subscription(Odometry, "/mobile_base_controller/odom", odom_cb, 10)

time.sleep(1.0)
msg = String(); msg.data = "START"
pub_cmd.publish(msg)
print("sent START", flush=True)

t0 = time.time()
last_log = 0
sent_decision = False
while time.time() - t0 < 200:
    rclpy.spin_once(node, timeout_sec=0.1)
    now = time.time()
    if "WAITING_FOR_DECISION" in state[0] and not sent_decision:
        m = String(); m.data = "LEFT"
        pub_cmd.publish(m)
        print("sent LEFT decision", flush=True)
        sent_decision = True
    if now - last_log > 0.2 and amcl[0] is not None:
        last_log = now
        p = amcl[0].pose.pose.position
        cov = amcl[0].pose.covariance[0]  # xx covariance
        lin_v = odom[0].twist.twist.linear.x if odom[0] else None
        ang_v = odom[0].twist.twist.angular.z if odom[0] else None
        rows.append([now - t0, state[0], p.x, p.y, cov, lin_v, ang_v])
    if sent_decision and ("TRIAL_COMPLETE" in state[0] or "ABORTED" in state[0]):
        break

print("final state:", state[0], flush=True)

with open("/tmp/localization_trace.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["t", "state", "x", "y", "cov_xx", "lin_v", "ang_v"])
    w.writerows(rows)
print(f"wrote {len(rows)} rows to /tmp/localization_trace.csv", flush=True)

node.destroy_node()
rclpy.shutdown()
