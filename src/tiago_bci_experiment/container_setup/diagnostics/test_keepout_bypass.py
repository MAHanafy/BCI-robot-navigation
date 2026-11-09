#!/usr/bin/env python3
"""
Sends a raw NavigateToPose goal directly to (15.0, 0.0) -- a point deep in
keepout territory that the global costmap currently (incorrectly, per the
bounds-limiting bug) reports as free -- to see whether Nav2 accepts it and
how far the robot actually gets before something stops it.
"""
import rclpy, time
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseWithCovarianceStamped

rclpy.init()
node = Node("keepout_bypass_test")
client = ActionClient(node, NavigateToPose, "navigate_to_pose")

pose_holder = [None]
def pose_cb(msg):
    pose_holder[0] = msg
node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", pose_cb, 10)

print("waiting for action server...", flush=True)
client.wait_for_server(timeout_sec=15)

goal = NavigateToPose.Goal()
goal.pose.header.frame_id = "map"
goal.pose.pose.position.x = 15.0
goal.pose.pose.position.y = 0.0
goal.pose.pose.orientation.w = 1.0

print("sending goal to (15.0, 0.0) -- inside keepout territory per the mask...", flush=True)
send_future = client.send_goal_async(goal)
rclpy.spin_until_future_complete(node, send_future, timeout_sec=15)
goal_handle = send_future.result()
if goal_handle is None or not goal_handle.accepted:
    print("GOAL REJECTED outright", flush=True)
else:
    print("GOAL ACCEPTED -- Nav2 did not reject a goal inside keepout territory", flush=True)
    result_future = goal_handle.get_result_async()

    t0 = time.time()
    last_print = 0
    while time.time() - t0 < 60:
        rclpy.spin_once(node, timeout_sec=0.2)
        if time.time() - last_print > 2 and pose_holder[0]:
            last_print = time.time()
            p = pose_holder[0].pose.pose.position
            print(f"  t={time.time()-t0:.1f}s pos=({p.x:.2f},{p.y:.2f})", flush=True)
        if result_future.done():
            break

    if result_future.done():
        result = result_future.result()
        print(f"final status code: {result.status}", flush=True)
    else:
        print("did not finish within 60s, cancelling", flush=True)
        goal_handle.cancel_goal_async()

if pose_holder[0]:
    p = pose_holder[0].pose.pose.position
    print(f"FINAL robot position: ({p.x:.3f}, {p.y:.3f})", flush=True)

node.destroy_node()
rclpy.shutdown()
