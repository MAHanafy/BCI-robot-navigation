#!/usr/bin/env python3
"""test_pause_resume.py -- unit test of the coordinator's PAUSE (2026-11-20):
a Wi-Fi gap makes the guard send PAUSE; the current leg is stopped and re-sent
through the departure gate once alignment is good, or the trial aborts after
pause_hold_sec. No ROS graph, no robot.

    python3 test_pause_resume.py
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


def coord(state=ExperimentState.NAVIGATING_TO_DECISION_POINT, active=True, spin=False):
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    c.logs, c.sent, c.aborted, c.cancelled, c.redispatched = [], [], [], [], []
    log = types.SimpleNamespace(info=lambda m: c.logs.append(m), warn=lambda m: c.logs.append(m), error=lambda m: None)
    c.get_logger = lambda: log
    c.alignment_topic = '/lab/alignment'
    c.departure_min_alignment, c.departure_window_sec, c.departure_hold_sec = 60.0, 2.0, 10.0
    c.pause_hold_sec = 15.0
    c._align, c._held_goal = deque(), None
    c._spin_active = spin
    c.trial_pause_count = 0
    c.state = state
    c._current_goal_handle = object() if active else None
    c.last_nav_target_pose, c.last_nav_goal_name = 'POSE_C2', 'C2'
    c._nav_goal_generation = 0
    c._send_nav_goal_now = lambda pose, name: c.sent.append((pose, name))
    c.cancel_active_nav_goal = lambda: (c.cancelled.append(1), setattr(c, '_current_goal_handle', None),
                                        setattr(c, '_spin_active', False))
    c.abort_current_trial = lambda reason='': (c.aborted.append(reason), setattr(c, '_held_goal', None))
    c.dispatch_return_hop = lambda: c.redispatched.append(getattr(c, '_spun_for_hop', None))
    c.cancel_event = 'NONE'
    return c


def feed(c, values):
    now = time.time()
    for i, v in enumerate(values):
        c._align.append((now - (len(values) - i) * 0.2, v))


# 1. PAUSE while driving: goal cancelled, same goal held (15 s), state unchanged
c = coord()
c.pause_and_resume('test')
check('pause stops the leg', c.cancelled == [1])
check('same goal held, 15 s limit', c._held_goal is not None and c._held_goal[:2] == ('POSE_C2', 'C2')
      and c._held_goal[3] == 15.0, str(c._held_goal))
check('trial state unchanged', c.state == ExperimentState.NAVIGATING_TO_DECISION_POINT)
check('counted', c.trial_pause_count == 1)
# 2. no data yet -> still held; data back and good -> same goal re-sent
c.update_state_machine()
check('no alignment readings -> still held', c.sent == [] and c._held_goal is not None)
feed(c, [84, 86, 88, 85, 83])
c.update_state_machine()
check('alignment good -> same goal re-sent', c.sent == [('POSE_C2', 'C2')] and c._held_goal is None)
# 3. a second PAUSE while held is ignored
c = coord(); c.pause_and_resume('a'); c.pause_and_resume('b')
check('second PAUSE while held ignored', c.cancelled == [1] and c.trial_pause_count == 1)
# 4. hold expires -> abort "not trusted"
c = coord(); c.pause_and_resume('gap')
c._held_goal = c._held_goal[:2] + (time.time() - 16, 15.0)
c.update_state_machine()
check('no trusted localization for 15 s -> abort', len(c.aborted) == 1 and 'for 15 s' in c.aborted[0], c.aborted[0] if c.aborted else '')
# 5. still within 15 s (but past the 10 s departure hold) -> keep waiting
c = coord(); c.pause_and_resume('gap')
c._held_goal = c._held_goal[:2] + (time.time() - 12, 15.0)
c.update_state_machine()
check('12 s into a pause -> still waiting (pause limit, not 10 s gate)', c.aborted == [] and c._held_goal is not None)
# 6. PAUSE with no active goal (robot already still) -> nothing
c = coord(active=False); c.pause_and_resume('x')
check('no active goal -> no-op', c.cancelled == [] and c._held_goal is None)
# 7. PAUSE in IDLE / WAITING_FOR_DECISION -> nothing
for st in (ExperimentState.IDLE, ExperimentState.WAITING_FOR_DECISION, ExperimentState.ABORTED):
    c = coord(state=st); c.pause_and_resume('x')
    check(f'{st.value} -> no-op', c.cancelled == [] and c._held_goal is None)
# 8. PAUSE during a turn in place on the way home -> turn redone after the gap
c = coord(state=ExperimentState.RETURNING_TO_START, spin=True)
c._spun_for_hop = 3
c.pause_and_resume('gap')
check('pause during turn -> held as re-turn', c._held_goal is not None and c._held_goal[1] == '__RESPIN__')
feed(c, [80, 82, 85, 84, 81])
c.update_state_machine()
check('re-turn: dispatch_return_hop with turn flag reset', c.redispatched == [-1] and c.sent == [])
# 9. old 3-element held goal from the departure gate still works (10 s limit)
c = coord(); c._held_goal = ('P', 'C1', time.time() - 11)
c.update_state_machine()
check('departure-gate hold (no limit given) still aborts after 10 s', len(c.aborted) == 1 and 'for 10 s' in c.aborted[0])
print('RESULT', 'PASS' if not fails else f'{fails} FAIL')
