#!/usr/bin/env python3
"""test_departure_gate.py -- unit test of the coordinator's departure gate
(no trial or return leg starts unless the guard's recent alignment is good).
No ROS graph, no robot.

    python3 test_departure_gate.py
"""
import os
import sys
import time
import types
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
from tiago_bci_experiment.experiment_coordinator import ExperimentCoordinator, ExperimentState  # noqa: E402

fails = 0


def check(name, cond, extra=''):
    global fails
    fails += not cond
    print(f"{'ok  ' if cond else 'FAIL'} {name}  {extra}")


def coord():
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    c.logs, c.sent, c.aborted = [], [], []
    log = types.SimpleNamespace(info=lambda m: c.logs.append(m), warn=lambda m: c.logs.append(m), error=lambda m: None)
    c.get_logger = lambda: log
    c.alignment_topic = '/lab/alignment'
    c.departure_min_alignment, c.departure_window_sec, c.departure_hold_sec = 60.0, 2.0, 10.0
    c._align, c._held_goal = deque(), None
    c.state = ExperimentState.NAVIGATING_TO_DECISION_POINT
    c._send_nav_goal_now = lambda pose, name: c.sent.append(name)
    c.abort_current_trial = lambda reason='': (c.aborted.append(reason), setattr(c, '_held_goal', None))
    c.cancel_event = 'NONE'
    return c


def feed(c, values, ago=0.0):
    now = time.time()
    for i, v in enumerate(values):
        c._align.append((now - ago - (len(values) - i) * 0.2, v))


c = coord(); feed(c, [85, 82, 88, 90, 84])
c.send_nav_goal(None, 'C1')
check('good alignment -> goal sent at once', c.sent == ['C1'] and c._held_goal is None)

c = coord(); feed(c, [20, 18, 25, 22, 19])
c.send_nav_goal(None, 'C1')
check('poor alignment -> goal held', c.sent == [] and c._held_goal is not None)
c._align.clear(); feed(c, [80, 84, 86, 83, 85])
c.update_state_machine()
check('alignment recovers -> held goal sent', c.sent == ['C1'] and c._held_goal is None)

c = coord(); feed(c, [20, 18, 25, 22, 19])
c.send_nav_goal(None, 'RETURN_C5')
c._held_goal = (None, 'RETURN_C5', time.time() - 11)
c.update_state_machine()
check('still poor after 10 s -> abort, robot kept still', c.sent == [] and c.aborted and
      'not trusted' in c.aborted[0] and c.cancel_event == 'LOCALIZATION_NOT_TRUSTED', c.aborted[0][:70] if c.aborted else '')

c = coord(); feed(c, [85, 82, 30, 88, 84])
c.send_nav_goal(None, 'C1')
check('one reading far below (30%) -> held', c.sent == [])

c = coord()
c.send_nav_goal(None, 'C1')
check('no guard readings at all -> held (guard not running)', c.sent == [] and 'guard running' in c.logs[-1])

c = coord(); feed(c, [20, 18], ago=0)
c.alignment_topic = ''
c.send_nav_goal(None, 'C1')
check('gate disabled (simulation) -> sent', c.sent == ['C1'])
print('RESULT', 'PASS' if not fails else f'{fails} FAIL')
