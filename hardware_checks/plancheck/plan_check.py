#!/usr/bin/env python3
"""Ask Nav2's planner (real map + keepout mask) for every leg the experiment
can request; report path length, and min keepout-mask clearance along it."""
import math, sys, time, yaml, numpy as np, rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import ComputePathToPose
from geometry_msgs.msg import PoseStamped
from PIL import Image
from scipy.ndimage import distance_transform_edt
W = '/home/user/exchange/tiago_ws/src/config'
wp = yaml.safe_load(open(f'{W}/waypoints/'+__import__("os").environ.get("HW_MAZE_NAME","hardware_room")+'_waypoints.yaml'))
P = wp['waypoints']; seq = ['START'] + wp['corner_sequence'] + ['GOAL']
my = yaml.safe_load(open(f'{W}/keepout_masks/'+__import__("os").environ.get("HW_MAZE_NAME","hardware_room")+'_keepout_mask.yaml'))
mask = np.array(Image.open(f'{W}/keepout_masks/' + my['image'])); res = my['resolution']; ox, oy = my['origin'][:2]; H = mask.shape[0]
free_dist = distance_transform_edt(mask >= 254) * res      # distance to the nearest non-fully-free cell
lethal_dist = distance_transform_edt(mask > 0) * res        # distance to the nearest lethal (0) cell
legs = [(a, b, 'forward') for a, b in zip(seq, seq[1:])]
for c in wp['corner_sequence']:
    legs += [(c, f'{c}_WRONG', 'wrong turn'), (f'{c}_WRONG', c, 'correction')]
legs += [(b, a, 'return hop') for a, b in zip(seq, seq[1:])]
def pose(name):
    p = PoseStamped(); p.header.frame_id = 'map'; w = P[name]
    p.pose.position.x, p.pose.position.y = w['x'], w['y']
    p.pose.orientation.z, p.pose.orientation.w = math.sin(w['yaw'] / 2), math.cos(w['yaw'] / 2)
    return p
rclpy.init(); n = rclpy.create_node('plan_check')
cl = ActionClient(n, ComputePathToPose, 'compute_path_to_pose')
if not cl.wait_for_server(timeout_sec=60): sys.exit('planner not available')
time.sleep(3)
bad = 0
for a, b, kind in legs:
    g = ComputePathToPose.Goal(); g.goal = pose(b); g.start = pose(a); g.use_start = True; g.planner_id = 'GridBased'
    f = cl.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=20)
    h = f.result(); rf = h.get_result_async(); rclpy.spin_until_future_complete(n, rf, timeout_sec=20)
    path = rf.result().result.path.poses if rf.result() else []
    if not path:
        bad += 1; print(f'  FAIL  {kind:11s} {a:>9s} -> {b:<9s}: no path'); continue
    xy = np.array([(p.pose.position.x, p.pose.position.y) for p in path])
    L = float(np.sum(np.hypot(*np.diff(xy, axis=0).T)))
    cols = ((xy[:, 0] - ox) / res).astype(int); rows = (H - 1 - (xy[:, 1] - oy) / res).astype(int)
    lc = float(lethal_dist[rows, cols].min())
    straight = math.hypot(P[b]['x'] - P[a]['x'], P[b]['y'] - P[a]['y'])
    flag = '' if lc >= 0.25 and L < straight * 1.6 + 0.5 else '  <-- check'
    if flag: bad += 1
    print(f'  ok    {kind:11s} {a:>9s} -> {b:<9s}: {L:5.2f} m (straight {straight:4.2f}), min clearance to keepout {lc:.2f} m{flag}')
print(f'\n{len(legs) - bad}/{len(legs)} legs clean')
