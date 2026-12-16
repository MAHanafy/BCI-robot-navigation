#!/usr/bin/env python3
"""test_return_route.py -- unit test: the return route starts at the corner
behind the robot (no full-maze drive after an early abort). No ROS, no robot.

    python3 test_return_route.py
"""
import os
import sys
import types

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src'))
from tiago_bci_experiment.experiment_coordinator import ExperimentCoordinator  # noqa: E402

WP = yaml.safe_load(open(os.path.join(HERE, '..', '..', 'src', 'config', 'waypoints', 'hardware_room_v2_waypoints.yaml')))
W = WP['waypoints']


def mid(a, b, t=0.5):
    return (W[a]['x'] + t * (W[b]['x'] - W[a]['x']), W[a]['y'] + t * (W[b]['y'] - W[a]['y']), 0.0)


def route_for(pose):
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    c.waypoints, c.corner_sequence = W, WP['corner_sequence']
    c.current_pose_xy_yaw = lambda: pose
    return c.return_route_from_here()


cases = [
    ('at GOAL', (W['GOAL']['x'], W['GOAL']['y'], 0), ['C6', 'C5', 'C4', 'C3', 'C2', 'C1', 'START'], 'GOAL'),
    ('just left START (aborted early)', mid('START', 'C1', 0.15), ['START'], 'C1'),
    ('between C2 and C3', mid('C2', 'C3'), ['C2', 'C1', 'START'], 'C3'),
    ('at C4', (W['C4']['x'], W['C4']['y'], 0), ['C3', 'C2', 'C1', 'START'], 'C4'),
    ('in the C3 dead end', (W['C3_WRONG']['x'], W['C3_WRONG']['y'], 0), ['C3', 'C2', 'C1', 'START'], 'C3_WRONG'),
    ('in the C6 dead end', (W['C6_WRONG']['x'], W['C6_WRONG']['y'], 0), ['C6', 'C5', 'C4', 'C3', 'C2', 'C1', 'START'], 'C6_WRONG'),
    ('position unknown -> full route', None, ['C6', 'C5', 'C4', 'C3', 'C2', 'C1', 'START'], 'GOAL'),
]
fails = 0
for name, pose, want, prev in cases:
    r, p = route_for(pose)
    ok = r == want and p == prev
    fails += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {name:32s} -> {' > '.join(r)}  (first hop from {p})")
print('RESULT', 'PASS' if not fails else f'{fails} FAIL')
