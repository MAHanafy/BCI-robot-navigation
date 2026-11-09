#!/usr/bin/env python3
import math, time, yaml, sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import Odometry

WP_FILE = "/home/user/exchange/tiago_ws/src/config/waypoints/maze_waypoints.yaml"

def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw/2.0), math.cos(yaw/2.0))

class Tester(Node):
    def __init__(self):
        super().__init__("phase2_tester")
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.amcl_pose = None
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.amcl_cb, 10)
        with open(WP_FILE) as f:
            self.wp = yaml.safe_load(f)["waypoints"]

    def amcl_cb(self, msg):
        self.amcl_pose = msg.pose.pose

    def set_initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        msg.pose.covariance[0] = 0.1
        msg.pose.covariance[7] = 0.1
        msg.pose.covariance[35] = 0.05
        for _ in range(5):
            self.pose_pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.2)
        time.sleep(1.0)

    def send_goal(self, name):
        wp = self.wp[name]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = float(wp["x"])
        goal.pose.pose.position.y = float(wp["y"])
        qx, qy, qz, qw = yaw_to_quat(float(wp["yaw"]))
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.nav_client.wait_for_server()
        send_future = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            return False, None, "REJECTED"
        result_future = goal_handle.get_result_async()
        t0 = time.time()
        while not result_future.done() and time.time() - t0 < 40:
            rclpy.spin_once(self, timeout_sec=0.2)
        if not result_future.done():
            return False, None, "TIMEOUT"
        result = result_future.result()
        status = result.status  # 4 = SUCCEEDED
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.2)
        final = self.amcl_pose
        ok = (status == 4)
        return ok, final, status

def pose_err(final_pose, wp):
    dx = final_pose.position.x - wp["x"]
    dy = final_pose.position.y - wp["y"]
    dist = math.hypot(dx, dy)
    qz, qw = final_pose.orientation.z, final_pose.orientation.w
    yaw = 2*math.atan2(qz, qw)
    yaw_err = abs(math.degrees(((yaw - wp["yaw"] + math.pi) % (2*math.pi)) - math.pi))
    return dist, yaw_err

def main():
    rclpy.init()
    node = Tester()
    node.get_logger().info("Setting initial pose at START")
    node.set_initial_pose(node.wp["START"]["x"], node.wp["START"]["y"], node.wp["START"]["yaw"])

    results = []
    sequence = ["P1", "GOAL_LEFT", "P1", "GOAL_RIGHT", "START"]
    for run in range(1, 4):
        print(f"\n=== RUN {run} ===")
        for name in sequence:
            ok, final, status = node.send_goal(name)
            if ok and final is not None:
                dist, yaw_err = pose_err(final, node.wp[name])
                print(f"  {name}: SUCCEEDED  final_err={dist:.3f}m  yaw_err={yaw_err:.1f}deg")
                results.append((run, name, True, dist, yaw_err))
            else:
                print(f"  {name}: FAILED (status={status})")
                results.append((run, name, False, None, None))

    print("\n=== SUMMARY ===")
    n_ok = sum(1 for r in results if r[2])
    print(f"{n_ok}/{len(results)} goals succeeded")
    for name in ["P1", "GOAL_LEFT", "GOAL_RIGHT", "START"]:
        dists = [r[3] for r in results if r[1]==name and r[2]]
        yaws = [r[4] for r in results if r[1]==name and r[2]]
        if dists:
            print(f"{name}: max_pos_err={max(dists):.3f}m  max_yaw_err={max(yaws):.1f}deg  (tolerance: 0.20m / 15deg)")

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
