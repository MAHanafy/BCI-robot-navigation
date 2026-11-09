#!/usr/bin/env bash
# seed_start_pose.sh -- (lab network only) give OUR AMCL a START pose WITH spread
# (sd 0.15 m, 8 deg), then 40 no-motion updates, then the G1 check.
# Why: the initial pose from params has zero covariance, so all particles sit
# on one point and a stationary robot can never correct a few cm of parking
# error (2026-11-08: 45% -> 92% within 10 cm). Reads START from the waypoints.
source /opt/pal/alum/setup.bash && source /home/user/exchange/tiago_ws/install/setup.bash
source /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/lab_env.sh >/dev/null
python3 - <<'PY'
import math, time, rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
rclpy.init(args=['--ros-args','-r','/clock:=/lab/clock','-p','use_sim_time:=true'])
n = rclpy.create_node('lab_spread_init', enable_rosout=False)
p = n.create_publisher(PoseWithCovarianceStamped, '/lab/initialpose', 1)
t0=time.time()
while p.get_subscription_count()==0 and time.time()-t0<10: rclpy.spin_once(n, timeout_sec=0.2)
for _ in range(10): rclpy.spin_once(n, timeout_sec=0.1)
m = PoseWithCovarianceStamped(); m.header.frame_id='map'; m.header.stamp=n.get_clock().now().to_msg()
import yaml; w=yaml.safe_load(open("/home/user/exchange/tiago_ws/src/config/waypoints/"+__import__("os").environ.get("HW_MAZE_NAME","hardware_room_v2")+"_waypoints.yaml"))["waypoints"][__import__("os").environ.get("SEED_POINT","START")]; yaw=w["yaw"] if not __import__("os").environ.get("SEED_YAW_DEG") else math.radians(float(__import__("os").environ["SEED_YAW_DEG"])); m.pose.pose.position.x=w["x"]; m.pose.pose.position.y=w["y"]
m.pose.pose.orientation.z=math.sin(yaw/2); m.pose.pose.orientation.w=math.cos(yaw/2)
c=[0.0]*36; c[0]=c[7]=0.15**2; c[35]=math.radians(8)**2; m.pose.covariance=c
p.publish(m); time.sleep(0.5); rclpy.spin_once(n, timeout_sec=0.2); print(f'spread initial pose at {__import__("os").environ.get("SEED_POINT","START")} sent (sd 0.15 m, 8 deg) to /lab/initialpose')
PY
sleep 2
if ros2 service list 2>/dev/null | grep -qx /lab/request_nomotion_update; then for i in $(seq 1 40); do ros2 service call /lab/request_nomotion_update std_srvs/srv/Empty >/dev/null 2>&1; sleep 0.3; done; else sleep 5; fi   # slam_toolbox localizer: no no-motion service
python3 /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/localization_check.py --point ${SEED_POINT:-START} | grep -E 'AMCL|laser|vs START|READ'
