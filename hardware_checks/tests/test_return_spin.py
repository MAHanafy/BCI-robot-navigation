#!/usr/bin/env python3
"""test_return_spin.py -- unit test of the coordinator's turn-in-place before
the return trip (return_spin_first), with a mocked Nav2 Spin server. No ROS
graph, no robot.

    python3 test_return_spin.py
"""
import math
import os
import sys
import types

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src'))
from action_msgs.msg import GoalStatus  # noqa: E402
from builtin_interfaces.msg import Time as TimeMsg  # noqa: E402
from tiago_bci_experiment.experiment_coordinator import ExperimentCoordinator, ExperimentState  # noqa: E402

WP = yaml.safe_load(open(os.path.join(HERE, '..', '..', 'src', 'config', 'waypoints',
                                      'hardware_room_v2_waypoints.yaml')))


class Done:
    def __init__(self, value):
        self.v = value

    def result(self):
        return self.v

    def add_done_callback(self, cb):
        cb(self)


class FakeSpin:
    def __init__(self, accept=True, status=GoalStatus.STATUS_SUCCEEDED, available=True):
        self.goals, self.accept, self.status, self.available = [], accept, status, available

    def wait_for_server(self, timeout_sec=0):
        return self.available

    def send_goal_async(self, goal):
        self.goals.append(goal.target_yaw)
        handle = types.SimpleNamespace(accepted=self.accept,
                                       get_result_async=lambda: Done(types.SimpleNamespace(status=self.status)))
        return Done(handle)


def coordinator(pose, spin):
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    log = types.SimpleNamespace(info=lambda *a: None, warn=lambda m: c.logs.append(m), error=lambda *a: None)
    c.logs = []
    c.get_logger = lambda: log
    c.waypoints = WP['waypoints']
    c.corner_sequence = WP['corner_sequence']
    c.multi_decision_mode = True
    c.return_spin_first = True
    c.spin_action_name = '/lab/spin'
    c._spin_client = spin
    c._nav_goal_generation = 0
    c._current_goal_handle = None
    c.state = ExperimentState.TRIAL_COMPLETE
    c.set_state = lambda s, reason='': (setattr(c, 'state', s), c.logs.append(reason))
    c.reset_leg_metrics = lambda: None
    c.current_pose_xy_yaw = lambda: pose
    c.return_face_travel = True
    c.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=TimeMsg))
    c.abort_current_trial = lambda reason='': c.logs.append('ABORT ' + reason)
    c.hops = []
    c.send_nav_goal = lambda pose, goal_name: c.hops.append(goal_name.replace('RETURN_', ''))
    c.spin_settle_sec = 1.0
    c._after = lambda delay, fn: (c.logs.append(f'pause {delay}'), fn())   # run the post-spin pause at once
    return c


g = WP['waypoints']['GOAL']
fails = 0


def check(name, cond, extra=''):
    global fails
    fails += not cond
    print(f"{'ok  ' if cond else 'FAIL'} {name}  {extra}")


# 1. at GOAL facing the arrival heading -> spin ~180 deg, then first hop C6
spin = FakeSpin()
c = coordinator((g['x'], g['y'], g['yaw']), spin)
c.return_to_start()
want = math.degrees(math.atan2(WP['waypoints']['C6']['y'] - g['y'], WP['waypoints']['C6']['x'] - g['x']))
check('spins first at GOAL', len(spin.goals) == 1, f"turn {math.degrees(spin.goals[0]):+.0f} deg (facing {want:.0f} deg after)" if spin.goals else '')
check('then drives to C6', c.hops == ['C6'], str(c.hops))
check('pauses after the spin before driving', 'pause 1.0' in c.logs)

# 2. already facing C6 (within 60 deg) -> no spin
spin = FakeSpin()
c = coordinator((g['x'], g['y'], math.radians(want + 20)), spin)
c.return_to_start()
check('no spin when already facing C6', spin.goals == [] and c.hops == ['C6'])

# 3. spin fails -> still drives (old behaviour), with a warning
spin = FakeSpin(status=GoalStatus.STATUS_ABORTED)
c = coordinator((g['x'], g['y'], g['yaw']), spin)
c.return_to_start()
check('spin failure falls back to driving', c.hops == ['C6'] and any('Spin ended' in m for m in c.logs))

# 4. spin server missing -> drives directly
spin = FakeSpin(available=False)
c = coordinator((g['x'], g['y'], g['yaw']), spin)
c.return_to_start()
check('no spin server -> drives directly', spin.goals == [] and c.hops == ['C6'])

# 5. operator CANCEL during the spin (generation bumped) -> no hop dispatched
spin = FakeSpin()
c = coordinator((g['x'], g['y'], g['yaw']), spin)
spin.send_goal_async = lambda goal: (setattr(c, '_nav_goal_generation', c._nav_goal_generation + 1),
                                     Done(types.SimpleNamespace(accepted=True,
                                          get_result_async=lambda: Done(types.SimpleNamespace(status=4)))))[1]
c.return_to_start()
check('cancelled spin does not continue the return', c.hops == [])

# 6. unknown pose -> drives directly
spin = FakeSpin()
c = coordinator(None, spin)
c.return_to_start()
check('unknown pose -> drives directly', spin.goals == [] and c.hops == ['C6'])
# 7. every return hop: spin before a hop only when its turn exceeds 60 deg
route = list(reversed(WP['corner_sequence'])) + ['START']
W = WP['waypoints']
expected, got = [], []
prev_name = 'GOAL'
for i, hop in enumerate(route):
    p_prev = W[prev_name]
    # robot stands on the previous waypoint, facing the way it arrived there
    arrive = math.atan2(p_prev['y'] - W[route[i - 2]]['y'], p_prev['x'] - W[route[i - 2]]['x']) if i >= 2 else \
        (W['GOAL']['yaw'] if i == 0 else math.atan2(W['C6']['y'] - W['GOAL']['y'], W['C6']['x'] - W['GOAL']['x']))
    want = math.atan2(W[hop]['y'] - p_prev['y'], W[hop]['x'] - p_prev['x'])
    turn = abs(math.degrees(math.atan2(math.sin(want - arrive), math.cos(want - arrive))))
    spin = FakeSpin()
    c = coordinator((p_prev['x'], p_prev['y'], arrive), spin)
    c.return_route, c.return_route_index, c._spun_for_hop = route, i, -1
    c.state = ExperimentState.RETURNING_TO_START
    c.dispatch_return_hop()
    expected.append(turn > 60)
    got.append(len(spin.goals) == 1)
    ok = c.hops == [hop] and (len(spin.goals) == 1) == (turn > 60)
    check(f'hop {prev_name:>5s} -> {hop:5s}', ok, f'turn needed {turn:5.0f} deg, spun: {len(spin.goals) == 1}')
    prev_name = hop
print('RESULT', 'PASS' if not fails else f'{fails} FAIL')
