#!/usr/bin/env python3
"""g2_goal.py -- G2: send ONE goal to OUR navigation (/lab/navigate_to_pose, lab
network only), log progress, cancel after --timeout. Never touches the robot's
own navigation.   python3 g2_goal.py C1 [--timeout 90]"""
import argparse, math, sys, time, yaml, rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
WP = '/home/user/exchange/tiago_ws/src/config/waypoints/hardware_room_waypoints.yaml'
ap = argparse.ArgumentParser(); ap.add_argument('point'); ap.add_argument('--timeout', type=float, default=90); ap.add_argument('--settle', type=int, default=25, help='no-motion AMCL updates before sending (0 = off)'); ap.add_argument('--from-point', help='arrive facing away from this point (reverse runs) instead of the recorded yaw')
a = ap.parse_args()
W_ = yaml.safe_load(open(WP))['waypoints']; w = dict(W_[a.point])
if a.from_point: f = W_[a.from_point]; w['yaw'] = math.atan2(w['y'] - f['y'], w['x'] - f['x'])
rclpy.init(args=['--ros-args', '-r', '/clock:=/lab/clock', '-p', 'use_sim_time:=true'])
n = rclpy.create_node('lab_g2_goal', enable_rosout=False)
c = ActionClient(n, NavigateToPose, '/lab/navigate_to_pose')
if not c.wait_for_server(timeout_sec=10): sys.exit('no /lab/navigate_to_pose server')
g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'
g.pose.pose.position.x, g.pose.pose.position.y = w['x'], w['y']
g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(w['yaw'] / 2), math.cos(w['yaw'] / 2)
last = [0.0]
def fb(m):
    f = m.feedback
    if time.time() - last[0] >= 1.0:
        last[0] = time.time(); p = f.current_pose.pose.position
        print(f'  t={time.time()-t0:5.1f}s at ({p.x:6.2f},{p.y:6.2f}) remaining {f.distance_remaining:5.2f} m recoveries {f.number_of_recoveries}', flush=True)
if a.settle:
    from std_srvs.srv import Empty
    sc = n.create_client(Empty, '/lab/request_nomotion_update'); sc.wait_for_service(timeout_sec=5)
    for _ in range(a.settle):
        rclpy.spin_until_future_complete(n, sc.call_async(Empty.Request()), timeout_sec=2); time.sleep(0.3)
    print(f'settled localization ({a.settle} no-motion updates)', flush=True)
t0 = time.time()
print(f'goal {a.point} ({w["x"]:.2f},{w["y"]:.2f}) sent to /lab/navigate_to_pose', flush=True)
fut = c.send_goal_async(g, feedback_callback=fb); rclpy.spin_until_future_complete(n, fut)
h = fut.result()
if not h.accepted: sys.exit('goal REJECTED')
res = h.get_result_async()
while not res.done():
    rclpy.spin_once(n, timeout_sec=0.1)
    if time.time() - t0 > a.timeout:
        print('TIMEOUT -- cancelling', flush=True); cf = h.cancel_goal_async(); rclpy.spin_until_future_complete(n, cf, timeout_sec=5); break
st = res.result().status if res.done() else None
print({4: 'RESULT: SUCCEEDED', 5: 'RESULT: CANCELED', 6: 'RESULT: ABORTED'}.get(st, f'RESULT: status {st}'), f'after {time.time()-t0:.1f} s', flush=True)
