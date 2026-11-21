#!/usr/bin/env python3
"""
Coverage sweep: drives the robot once through every corridor segment of the
large maze (both branches, all 7 turn vertices) right after localization,
before any real trial begins. This is a practical mitigation for the
confirmed Nav2 costmap-filter limitation (updateBounds() only repaints
regions near the robot's current position -- see the navigation-timeout /
"global costmap sync" section of docs/protocols/phase_test_protocols.md and
upstream Nav2 issue #5410): a fresh session's first trial has materially
weaker keepout protection along not-yet-visited stretches of the intended
corridor than a session that has already run a few trials.

Sends NavigateToPose goals directly (bypassing the experiment coordinator,
which only ever targets P1/GOAL_LEFT/GOAL_RIGHT) through every waypoint in
sequence, so both branches' full corridors -- including every turn -- get
real local-costmap exposure before the coordinator's first real trial.
"""
import rclpy, time, sys
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseWithCovarianceStamped

# Full sweep order: hits every named waypoint, both branches, all 7 turns.
SWEEP = [
    ("P1", 6.0, 0.0),
    ("L2", 6.0, 6.0), ("L3", 12.0, 6.0), ("L4", 12.0, 12.0), ("GOAL_LEFT", 18.0, 12.0),
    ("L4", 12.0, 12.0), ("L3", 12.0, 6.0), ("L2", 6.0, 6.0), ("P1", 6.0, 0.0),
    ("R2", 6.0, -6.0), ("R3", 12.0, -6.0), ("R4", 12.0, -12.0), ("GOAL_RIGHT", 18.0, -12.0),
    ("START", 0.0, 0.0),
]

rclpy.init()
node = Node("coverage_sweep")
client = ActionClient(node, NavigateToPose, "navigate_to_pose")
pose_holder = [None]
node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", lambda m: pose_holder.__setitem__(0, m), 10)

print("waiting for action server...", flush=True)
client.wait_for_server(timeout_sec=20)

t_start = time.time()
for name, x, y in SWEEP:
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x = x
    goal.pose.pose.position.y = y
    goal.pose.pose.orientation.w = 1.0

    print(f"--- sweeping to {name} ({x},{y}) ---", flush=True)
    send_future = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send_future, timeout_sec=15)
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        print(f"  goal to {name} REJECTED, skipping", flush=True)
        continue
    result_future = goal_handle.get_result_async()
    t0 = time.time()
    while time.time() - t0 < 90:
        rclpy.spin_once(node, timeout_sec=0.2)
        if result_future.done():
            break
    if result_future.done():
        result = result_future.result()
        print(f"  reached {name}, status={result.status}", flush=True)
    else:
        print(f"  {name} timed out after 90s, cancelling and continuing", flush=True)
        goal_handle.cancel_goal_async()
        time.sleep(2.0)

print(f"\nsweep complete in {time.time()-t_start:.1f}s", flush=True)
node.destroy_node()
rclpy.shutdown()
