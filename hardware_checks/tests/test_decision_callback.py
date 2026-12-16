#!/usr/bin/env python3
"""test_decision_callback.py -- unit test of the coordinator's decision intake
(experiment_coordinator.decision_callback + process_decision gate) without
ROS, Nav2 or the robot. Builds a bare coordinator object, opens a decision
window, and checks which messages are accepted.

    python3 test_decision_callback.py
"""
import json
import os
import sys
import time
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
from tiago_bci_experiment.experiment_coordinator import ExperimentCoordinator, ExperimentState  # noqa: E402


class Log:
    def __init__(self):
        self.lines = []

    def warn(self, m):
        self.lines.append(m)

    info = warning = error = debug = warn


def fresh():
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    c._log = Log()
    c.get_logger = lambda: c._log
    c.state = ExperimentState.WAITING_FOR_DECISION
    c.decision_window_start_time = time.time()
    c.confidence_threshold = 0.65
    c.target_direction = 'N/A'
    c.accepted = []
    # stop at the gate: record what would be accepted instead of navigating
    c.set_state = lambda s, reason='': setattr(c, 'state', s)
    c.handle_multi_decision = lambda: c.accepted.append((c.selected_direction, c.decision_confidence))
    c.dispatch_branch_goal = c.handle_multi_decision
    c.multi_decision_mode = True
    return c


def send(c, raw):
    c.decision_callback(types.SimpleNamespace(data=raw))
    return c.accepted[-1] if c.accepted else None


now = time.time
cases = [
    ('valid LEFT 0.80', lambda: json.dumps({'decision': 'LEFT', 'confidence': 0.80, 'timestamp': now()}), True),
    ('valid right lowercase', lambda: json.dumps({'decision': 'right', 'confidence': 0.9, 'timestamp': now()}), True),
    ('below gate 0.60', lambda: json.dumps({'decision': 'LEFT', 'confidence': 0.60, 'timestamp': now()}), False),
    ('exactly at gate 0.65', lambda: json.dumps({'decision': 'LEFT', 'confidence': 0.65, 'timestamp': now()}), True),
    ('confidence 1.5', lambda: json.dumps({'decision': 'LEFT', 'confidence': 1.5, 'timestamp': now()}), False),
    ('confidence NaN', lambda: '{"decision": "LEFT", "confidence": NaN, "timestamp": %f}' % now(), False),
    ('missing timestamp', lambda: json.dumps({'decision': 'LEFT', 'confidence': 0.9}), False),
    ('stale: stamped 5 s before window', lambda: json.dumps({'decision': 'LEFT', 'confidence': 0.9, 'timestamp': now() - 5}), False),
    ('old plain string LEFT', lambda: 'LEFT', False),
    ('old "LEFT:0.9" string', lambda: 'LEFT:0.9', False),
    ('not LEFT/RIGHT', lambda: json.dumps({'decision': 'UP', 'confidence': 0.9, 'timestamp': now()}), False),
    ('confidence as string "0.9"', lambda: json.dumps({'decision': 'LEFT', 'confidence': '0.9', 'timestamp': now()}), True),
]
fails = 0
for name, make, want in cases:
    c = fresh()
    time.sleep(0.01)
    got = send(c, make()) is not None
    ok = got == want
    fails += not ok
    print(f"{'ok  ' if ok else 'FAIL'} {name:34s} accepted={got}  {c._log.lines[-1][:70] if c._log.lines else ''}")

c = fresh()
c.state = ExperimentState.NAVIGATING_TO_DECISION_POINT
send(c, json.dumps({'decision': 'LEFT', 'confidence': 0.99, 'timestamp': now()}))
ok = not c.accepted
fails += not ok
print(f"{'ok  ' if ok else 'FAIL'} {'outside a decision window':34s} accepted={not ok}")
print('RESULT', 'PASS' if not fails else f'{fails} FAIL')
