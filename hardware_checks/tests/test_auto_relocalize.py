#!/usr/bin/env python3
"""test_auto_relocalize.py -- unit test of the coordinator's automatic pose recovery
(auto_relocalize, 2026-11-21): a held goal with bad alignment runs a pose search (here a
fake command), waits for it without aborting, then judges the re-seeded pose fresh.
No ROS graph, no robot.

    python3 test_auto_relocalize.py
"""
import os
import sys
import time
import types
from collections import deque

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
from tiago_bci_experiment.experiment_coordinator import ExperimentCoordinator, ExperimentState  # noqa: E402

fails = 0
OK_CMD = "python3 -c \"import time; time.sleep(0.6); print('current pose :  43% (walls 1)'); " \
         "print('far runner-up:  40%'); print('RELOCALIZE: re-seeded at the best pose')\""
NO_CMD = "python3 -c \"import sys; print('RELOCALIZE: no confident better pose'); sys.exit(1)\""
SLOW_CMD = "python3 -c \"import time; time.sleep(30)\""


def check(name, cond, extra=''):
    global fails
    fails += not cond
    print(f"{'ok  ' if cond else 'FAIL'} {name}  {extra}")


def coord(cmd=OK_CMD):
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    c.logs, c.sent, c.aborted = [], [], []
    log = types.SimpleNamespace(info=lambda m: c.logs.append(m), warn=lambda m: c.logs.append(m),
                                error=lambda m: c.logs.append(m))
    c.get_logger = lambda: log
    c.alignment_topic = '/lab/alignment'
    c.departure_min_alignment, c.departure_window_sec, c.departure_hold_sec = 60.0, 2.0, 10.0
    c.pause_hold_sec = 15.0
    c._align, c._held_goal = deque(), None
    c._spin_active, c._backup_active = False, False
    c.trial_pause_count, c.trial_relocalize_count = 0, 0
    c.auto_relocalize, c.auto_relocalize_cmd = True, cmd
    c.auto_relocalize_below, c.auto_relocalize_max_per_trial, c.auto_relocalize_timeout_sec = 55.0, 2, 120.0
    c._reloc = None
    c.state = ExperimentState.RETURNING_TO_START
    c._current_goal_handle = None
    c._send_nav_goal_now = lambda pose, name: c.sent.append(name)

    def abort(reason=''):
        c.aborted.append(reason)
        c.cancel_active_nav_goal()
    c.abort_current_trial = abort
    c.cancel_event = 'NONE'
    return c


def feed(c, values):
    now = time.time()
    for i, v in enumerate(values):
        c._align.append((now - (len(values) - i) * 0.2, v))


def wait_done(c, limit=10.0):
    t0 = time.time()
    while c._reloc is not None and time.time() - t0 < limit:
        c.update_state_machine()
        time.sleep(0.05)


# 1. held with alignment 43% -> search starts, robot held, no abort while it runs
c = coord()
c._held_goal = ('P', 'RETURN_C5', time.time() - 9.0, 10.0)
feed(c, [43, 44, 42, 43, 45])
c.update_state_machine()
check('bad alignment while held -> search started', c._reloc is not None and c.trial_relocalize_count == 1)
c._held_goal = c._held_goal[:2] + (time.time() - 20.0, 10.0)       # past the hold limit while searching
c.update_state_machine()
check('no abort while the search runs (even past the hold limit)', c.aborted == [] and c._held_goal is not None)
wait_done(c)
check('result logged', any('AUTO-RELOCALIZE result' in m and 're-seeded' in m for m in c.logs))
check('re-seeded -> old readings dropped, fresh hold window', len(c._align) == 0
      and time.time() - c._held_goal[2] < 2.0)
c.update_state_machine()
check('no readings yet -> still held (no second search)', c.sent == [] and c._reloc is None and c.trial_relocalize_count == 1)
feed(c, [88, 90, 91, 89, 90])
c.update_state_machine()
check('good alignment after re-seed -> same goal sent', c.sent == ['RETURN_C5'] and c._held_goal is None)
# 2. search finds nothing -> hold continues, aborts after its limit; one more try allowed per trial
c = coord(NO_CMD)
c._held_goal = ('P', 'RETURN_C5', time.time(), 10.0)
feed(c, [43, 44, 42, 43, 45])
c.update_state_machine(); wait_done(c)
check('no confident pose -> not re-seeded, readings kept', len(c._align) == 5 and any('no confident' in m for m in c.logs))
c.update_state_machine()
check('second try started (max 2 per trial)', c.trial_relocalize_count == 2)
wait_done(c)
c.update_state_machine()
check('third try not started', c.trial_relocalize_count == 2 and c._reloc is None)
c._held_goal = c._held_goal[:2] + (time.time() - 11.0, 10.0)
c.update_state_machine()
check('then aborts as not trusted', len(c.aborted) == 1 and 'not trusted' in c.aborted[0])
# 3. alignment 58% (mediocre, above 55) -> no search, normal gate behaviour
c = coord()
c._held_goal = ('P', 'C1', time.time(), 10.0)
feed(c, [58, 57, 59, 58, 58])
c.update_state_machine()
check('58% -> no search', c._reloc is None and c.trial_relocalize_count == 0)
# 4. off (simulation) -> no search
c = coord(); c.auto_relocalize = False
c._held_goal = ('P', 'C1', time.time(), 10.0); feed(c, [30, 30, 30, 30])
c.update_state_machine()
check('auto_relocalize off -> no search', c._reloc is None)
# 5. CANCEL during the search -> search process killed
c = coord(SLOW_CMD)
c._held_goal = ('P', 'C1', time.time(), 10.0); feed(c, [30, 30, 30, 30])
c.update_state_machine()
proc = c._reloc['proc']
c.cancel_active_nav_goal()
time.sleep(0.2)
check('cancel kills the search', c._reloc is None and proc.poll() is not None)
# 6. search hangs -> killed after the timeout, hold judged afresh
c = coord(SLOW_CMD); c.auto_relocalize_timeout_sec = 0.5
c._held_goal = ('P', 'C1', time.time(), 10.0); feed(c, [30, 30, 30, 30])
c.update_state_machine(); proc = c._reloc['proc']; time.sleep(0.7); c.update_state_machine()
check('hung search killed after timeout', c._reloc is None and proc.poll() is not None
      and any('timed out' in m for m in c.logs))
# 7. trial start resets the per-trial budget
check('per-trial counter reset exists in start_new_trial',
      'self.trial_relocalize_count = 0' in open(sys.modules[ExperimentCoordinator.__module__].__file__).read())
print('RESULT', 'PASS' if not fails else f'{fails} FAIL')
