#!/usr/bin/env python3
"""
Phase 7: Supervised keepout trials.
Runs N consecutive trials through the live T-junction corridor
(maze_waypoints.yaml / maze_keepout_mask.yaml), monitoring AMCL pose
continuously against the keepout mask to compute footprint clearance,
and checking Nav2 recoveries/result for each trial.
"""
import math, time, yaml, threading
import numpy as np
from scipy.ndimage import distance_transform_edt
from PIL import Image
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry

WP_FILE = "/home/user/exchange/tiago_ws/src/config/waypoints/maze_waypoints.yaml"
MASK_PNG = "/home/user/exchange/tiago_ws/src/config/keepout_masks/maze_keepout_mask.png"
MASK_YAML = "/home/user/exchange/tiago_ws/src/config/keepout_masks/keepout_filter_info.yaml"
MASK_META_YAML = "/home/user/exchange/tiago_ws/src/config/keepout_masks/maze_keepout_mask.yaml"

ROBOT_RADIUS = 0.275  # from nav_public_sim.yaml costmap robot_radius

def yaw_to_quat(yaw):
    return (0.0, 0.0, math.sin(yaw/2.0), math.cos(yaw/2.0))

class ClearanceMap:
    """Precomputed distance-to-nearest-keepout-cell map, in meters."""
    def __init__(self, png_path, meta_yaml_path):
        with open(meta_yaml_path) as f:
            meta = yaml.safe_load(f)
        self.res = meta["resolution"]
        self.ox, self.oy = meta["origin"][0], meta["origin"][1]
        img = np.array(Image.open(png_path))
        self.h, self.w = img.shape
        # free=254 (white), keepout=0 (black)
        free_mask = img >= 200  # True where free/allowed
        # distance_transform_edt gives distance (in pixels) from each True
        # cell to nearest False cell when we invert: we want distance from
        # free cells to nearest keepout cell, so compute EDT of free_mask
        # (distance to nearest False = nearest keepout pixel)
        dist_px = distance_transform_edt(free_mask)
        self.dist_m = dist_px * self.res

    def clearance_at(self, x, y):
        """Meters of clearance to nearest keepout cell (0 or negative-ish if inside keepout)."""
        col = int((x - self.ox) / self.res)
        row = int(self.h - 1 - ((y - self.oy) / self.res))
        if 0 <= row < self.h and 0 <= col < self.w:
            return float(self.dist_m[row, col])
        return -999.0  # outside mask entirely -> treat as violation


class Trial(Node):
    def __init__(self, cmap):
        super().__init__("phase7_trials")
        self.cmap = cmap
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl_cb, 10)
        with open(WP_FILE) as f:
            self.wp = yaml.safe_load(f)["waypoints"]
        self.min_clearance_during_trial = None
        self.footprint_violation = False
        self.sample_count = 0

    def _amcl_cb(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        c = self.cmap.clearance_at(x, y)
        self.sample_count += 1
        if self.min_clearance_during_trial is None or c < self.min_clearance_during_trial:
            self.min_clearance_during_trial = c
        if c < ROBOT_RADIUS:
            self.footprint_violation = True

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

    def converge_localization(self, duration_s=8.0):
        """Rotate in place briefly to let AMCL particle cloud converge,
        per the plan Phase 1 guidance, before starting trials."""
        from geometry_msgs.msg import Twist
        pub = self.create_publisher(Twist, "/mobile_base_controller/cmd_vel", 10)
        t0 = time.time()
        twist = Twist()
        twist.angular.z = 0.4
        while time.time() - t0 < duration_s:
            pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.1)
        pub.publish(Twist())  # stop
        rclpy.spin_once(self, timeout_sec=0.2)
        time.sleep(1.0)

    def run_trial(self, name, timeout_s=60):
        wp = self.wp[name]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.pose.position.x = float(wp["x"])
        goal.pose.pose.position.y = float(wp["y"])
        qx, qy, qz, qw = yaw_to_quat(float(wp["yaw"]))
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self.min_clearance_during_trial = None
        self.footprint_violation = False
        self.sample_count = 0
        num_recoveries = 0

        def feedback_cb(fb):
            nonlocal num_recoveries
            num_recoveries = fb.feedback.number_of_recoveries

        self.nav_client.wait_for_server()
        send_future = self.nav_client.send_goal_async(goal, feedback_callback=feedback_cb)
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()
        if not goal_handle.accepted:
            return {"result": "REJECTED"}
        result_future = goal_handle.get_result_async()
        t0 = time.time()
        while not result_future.done() and time.time() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.2)
        if not result_future.done():
            return {"result": "TIMEOUT", "min_clearance": self.min_clearance_during_trial,
                    "footprint_violation": self.footprint_violation, "samples": self.sample_count,
                    "recoveries": num_recoveries}
        result = result_future.result()
        status_map = {4: "SUCCEEDED", 5: "CANCELED", 6: "ABORTED"}
        return {
            "result": status_map.get(result.status, f"status={result.status}"),
            "min_clearance": self.min_clearance_during_trial,
            "footprint_violation": self.footprint_violation,
            "samples": self.sample_count,
            "recoveries": num_recoveries,
        }


def main():
    cmap = ClearanceMap(MASK_PNG, MASK_META_YAML)
    rclpy.init()
    node = Trial(cmap)
    node.get_logger().info("Setting initial pose at START")
    node.set_initial_pose(node.wp["START"]["x"], node.wp["START"]["y"], node.wp["START"]["yaw"])
    node.get_logger().info("Rotating in place to let AMCL converge (8s)...")
    node.converge_localization(8.0)

    # 10 trials: alternate hops through the corridor (single-hop goals),
    # covering straight segment (P1) and corner (GOAL_LEFT/GOAL_RIGHT).
    sequence = []
    for i in range(5):
        sequence.append("P1")
        sequence.append("GOAL_LEFT" if i % 2 == 0 else "GOAL_RIGHT")
    # that gives 10 trials total (P1, LEFT, P1, RIGHT, P1, LEFT, P1, RIGHT, P1, LEFT)
    # after each branch goal, return toward START-ish via P1 next iteration naturally

    results = []
    for i, name in enumerate(sequence, 1):
        print(f"--- Trial {i}/10: -> {name} ---", flush=True)
        r = node.run_trial(name)
        r["trial"] = i
        r["target"] = name
        results.append(r)
        res_str = r.get("result")
        mc = r.get("min_clearance")
        fv = r.get("footprint_violation")
        rec = r.get("recoveries")
        smp = r.get("samples")
        print("  result={} min_clearance={} footprint_violation={} recoveries={} samples={}".format(res_str, mc, fv, rec, smp), flush=True)

    print("\n=== PHASE 7 SUMMARY ===", flush=True)
    n_success = sum(1 for r in results if r["result"] == "SUCCEEDED")
    n_violations = sum(1 for r in results if r.get("footprint_violation"))
    min_clearance_overall = min((r["min_clearance"] for r in results if r.get("min_clearance") is not None), default=None)
    total_recoveries = sum(r.get("recoveries", 0) for r in results)
    print(f"Success rate: {n_success}/{len(results)} ({100*n_success/len(results):.0f}%)", flush=True)
    print(f"Footprint keepout violations: {n_violations}/{len(results)}", flush=True)
    print(f"Minimum clearance observed (any trial): {min_clearance_overall:.3f} m" if min_clearance_overall is not None else "no clearance data", flush=True)
    print(f"Total recovery behaviors triggered: {total_recoveries}", flush=True)
    print("Acceptance criteria: 0 footprint violations, >=90% success, robot_radius=0.275m", flush=True)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
