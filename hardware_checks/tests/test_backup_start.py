#!/usr/bin/env python3
"""test_backup_start.py -- unit test of the last return hop backing up into START
(return_backup_last, 2026-11-21), steered by the coordinator. Simulates the base
veering while reversing (first live try: 9 deg / 0.41 m sideways in 2 m).
No ROS graph, no robot.

    python3 test_backup_start.py
"""
import math
import os
import sys
import types

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'src'))
import tiago_bci_experiment.experiment_coordinator as ec  # noqa: E402
from tiago_bci_experiment.experiment_coordinator import ExperimentCoordinator, ExperimentState  # noqa: E402

fails = 0
SY = -2.78539
START = {'x': -0.924, 'y': 13.996, 'yaw': SY}
C1 = {'x': START['x'] + 5.46 * math.cos(SY), 'y': START['y'] + 5.46 * math.sin(SY), 'yaw': SY}
CLOCK = [1000.0]
ec.time = types.SimpleNamespace(time=lambda: CLOCK[0])


def check(name, cond, extra=''):
    global fails
    fails += not cond
    print(f"{'ok  ' if cond else 'FAIL'} {name}  {extra}")


class Fut:
    def __init__(self, v): self.v = v
    def result(self): return self.v
    def add_done_callback(self, cb): cb(self)


def at(along, side, err_deg):
    yaw = SY - math.radians(err_deg)
    return (START['x'] + along * math.cos(SY) - side * math.sin(SY),
            START['y'] + along * math.sin(SY) + side * math.cos(SY), yaw)


def coord(pose, align_ok=True):
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    c.logs, c.sent_nav, c.spins, c.cmds, c.aborted = [], [], [], [], []
    log = types.SimpleNamespace(info=lambda m: c.logs.append(m), warn=lambda m: c.logs.append(m),
                                error=lambda m: c.logs.append(m))
    c.get_logger = lambda: log
    c.waypoints = {'START': START, 'C1': C1, 'C2': {'x': C1['x'] - 1, 'y': C1['y'] + 2, 'yaw': 0.0}}
    c.return_route, c.return_route_index, c.return_first_prev = ['C1', 'START'], 1, 'C2'
    c.return_backup_last, c.return_backup_speed, c.return_backup_max_m = True, 0.12, 7.0
    c.return_backup_max_side_m, c.return_backup_heading_tol_deg = 0.5, 4.0
    c.return_backup_abort_side_m = 0.25
    c._backup_active = c._backup_skip = c._spin_active = False
    c._rev, c._cmd_pub = None, None
    c.return_spin_first, c.return_face_travel, c.spin_settle_sec = True, True, 0.0
    c._spun_for_hop = -1
    c.alignment_topic = '/lab/alignment'
    c.departure_hold_sec, c.pause_hold_sec = 10.0, 15.0
    c.alignment_ok = lambda: (align_ok, 'median 85%')
    c._held_goal, c._current_goal_handle = None, None
    c._nav_goal_generation, c.trial_pause_count = 0, 0
    c.state = ExperimentState.SETTLING_DURING_RETURN
    c.pose = pose
    c.current_pose_xy_yaw = lambda: c.pose
    c.set_state = lambda st, reason='': (setattr(c, 'state', st), c.logs.append(f'STATE {st.value}: {reason}'))
    c.reset_leg_metrics = lambda: None
    c.send_nav_goal = lambda pose, goal_name: c.sent_nav.append(goal_name)

    def abort(reason=''):
        c.aborted.append(reason)
        c.cancel_active_nav_goal()
        c.state = ExperimentState.ABORTED
    c.abort_current_trial = abort
    c.cancel_event = 'NONE'
    c._publish_cmd = lambda v, w: c.cmds.append((v, w))
    c.create_timer = lambda period, fn, callback_group=None: types.SimpleNamespace(cancel=lambda: None)
    c.callback_group = None

    sp = types.SimpleNamespace(wait_for_server=lambda timeout_sec=0: True)

    def send(goal):
        c.spins.append(goal)
        h = types.SimpleNamespace(accepted=True, cancel_goal_async=lambda: None)
        h.get_result_async = lambda: types.SimpleNamespace(add_done_callback=lambda cb: setattr(c, '_pending', cb))
        return Fut(h)
    sp.send_goal_async = send
    c._spin_client = sp
    c.spin_action_name = '/lab/spin'
    c._after = lambda d, fn: fn()
    c.create_pose_stamped = lambda wp: dict(wp)
    c.nav_action_name = '/lab/navigate_to_pose'
    return c


def run(c, veer=0.0, steps=1200):
    """Step the reverse at 10 Hz; the simulated base turns w + veer (rad/s) while moving."""
    for _ in range(steps):
        if c._rev is None:
            break
        n = len(c.cmds)
        c.reverse_step()
        if len(c.cmds) > n and c._rev is not None:
            v, w = c.cmds[-1]
            x, y, yaw = c.pose
            wr = w + (veer if abs(v) > 0.01 else 0.0)
            c.pose = (x + v * math.cos(yaw) * 0.1, y + v * math.sin(yaw) * 0.1, yaw + wr * 0.1)
        CLOCK[0] += 0.1
    return c


def plan(c):
    return c.backup_plan(c.pose)


# 1. straight case: from C1 on the line -> reaches START, stops, settles
c = coord(at(5.47, 0.0, 0.0)); c.dispatch_return_hop()
check('no turn when heading within 4 deg', c.spins == [])
check('reverse started (no forward NavigateToPose)', c._backup_active and c.sent_nav == [])
run(c)
a, s, e = plan(c)
check('reaches START (within 3 cm along)', abs(a) < 0.05 and c.state == ExperimentState.SETTLING_DURING_RETURN,
      f'along {a:+.3f} side {s:+.3f}')
check('commands are reverse only, <= 0.12 m/s, |w| <= 0.3', all(v <= 0 and v >= -0.12 - 1e-9 and abs(w) <= 0.3 + 1e-9
                                                               for v, w in c.cmds))
check('stopped with zero command', c.cmds[-1] == (0.0, 0.0) and not c._backup_active)
check('gentle start (first command <= 0.06 m/s)', abs(c.cmds[0][0]) <= 0.06, str(c.cmds[0]))
# 2. veering base like tonight (-0.17 m start, 2.4 deg off, base veers ~0.08 rad/s): steered back
c = coord(at(5.47, -0.17, 2.4)); c.dispatch_return_hop()
mx = [0.0]
orig = c.reverse_step
def tracked():
    orig(); mx[0] = max(mx[0], abs(plan(c)[1]))
c.reverse_step = tracked
run(c, veer=0.08)
a, s, e = plan(c)
check('veering base: still reaches START', c.state == ExperimentState.SETTLING_DURING_RETURN and abs(a) < 0.05,
      f'along {a:+.3f} side {s:+.3f} heading {math.degrees(e):+.1f}')
check('veering base: max side offset < 0.2 m', mx[0] < 0.2, f'max {mx[0]:.3f}')
check('veering base: ends < 0.10 m beside the line', abs(s) < 0.10, f'{s:+.3f}')
check('veering base: ends heading within 10 deg', abs(math.degrees(e)) < 10, f'{math.degrees(e):+.1f}')
# 3. other veer direction
c = coord(at(5.47, 0.15, -3.0)); c.dispatch_return_hop(); run(c, veer=-0.08)
a, s, e = plan(c)
check('veer the other way: reaches START, < 0.10 m beside', c.state == ExperimentState.SETTLING_DURING_RETURN
      and abs(s) < 0.10, f'side {s:+.3f}')
# 4. drift beyond 0.25 m (base slews hard) -> abort, robot stopped
c = coord(at(5.47, 0.0, 0.0)); c.dispatch_return_hop(); run(c, veer=0.6)
check('runaway veer -> abort beside the line, zero command', len(c.aborted) == 1 and 'beside the START line' in c.aborted[0]
      and c.cmds[-1] == (0.0, 0.0) and not c._backup_active, c.aborted[0] if c.aborted else '')
# 5. turn first when 86 deg off, then reverse
c = coord(at(5.47, 0.0, -86.0)); c.dispatch_return_hop()
check('turns first when 86 deg off', len(c.spins) == 1 and abs(math.degrees(c.spins[0].target_yaw) + 86) < 0.5,
      str([round(math.degrees(g.target_yaw), 1) for g in c.spins]))
check('no reverse during the turn', not c._backup_active)
c.pose = at(5.47, 0.0, 1.0)
cb = c._pending; c._pending = None; cb(Fut(types.SimpleNamespace(status=4)))
check('after the turn: reverse starts, no second turn', len(c.spins) == 1 and c._backup_active)
# 6. gate holds
c = coord(at(5.47, 0.0, 0.0), align_ok=False); c.dispatch_return_hop()
check('gate holds the reverse', not c._backup_active and c._held_goal is not None and c._held_goal[1] == '__RESPIN__')
# 7. off the line -> old forward drive
c = coord(at(5.0, 0.8, 0.0)); c.dispatch_return_hop()
check('0.8 m beside the line -> old forward way', not c._backup_active and (c.sent_nav == ['RETURN_START'] or c.spins))
# 8. CANCEL (guard / operator) mid-reverse -> stops
c = coord(at(5.47, 0.0, 0.0)); c.state = ExperimentState.RETURNING_TO_START; c.dispatch_return_hop(); run(c, steps=50)
c.cancel_active_nav_goal()
check('CANCEL stops the reverse with zero command', c._rev is None and not c._backup_active and c.cmds[-1] == (0.0, 0.0))
# 9. PAUSE mid-reverse -> held, resume reverses the rest
c = coord(at(5.47, 0.0, 0.0)); c.dispatch_return_hop(); run(c, steps=200)
left = plan(c)[0]
c.pause_and_resume('gap')
check('PAUSE mid-reverse -> stopped and held', c._rev is None and c._held_goal is not None
      and c._held_goal[1] == '__RESPIN__' and any('back-up into START' in m for m in c.logs))
c._held_goal = None; c._spun_for_hop = -1; c.dispatch_return_hop(); run(c)
check('resume finishes the remaining distance', c.state == ExperimentState.SETTLING_DURING_RETURN
      and abs(plan(c)[0]) < 0.05, f'was {left:.2f} m to go')
# 10. pose lost for > 3 s -> abort
c = coord(at(5.47, 0.0, 0.0)); c.dispatch_return_hop(); run(c, steps=20)
c.current_pose_xy_yaw = lambda: None
for _ in range(35):
    c.reverse_step(); CLOCK[0] += 0.1
check('no pose 3 s -> abort, stopped', len(c.aborted) == 1 and 'no robot pose' in c.aborted[0] and c.cmds[-1] == (0.0, 0.0))
# 11. already on START
c = coord(at(0.02, 0.0, 0.0)); c.dispatch_return_hop()
check('already on START -> settle, no reverse', not c._backup_active and c.state == ExperimentState.SETTLING_DURING_RETURN)
# 12. other hops unaffected
c = coord(at(5.47, 0.0, 0.0)); c.return_route, c.return_route_index = ['C2', 'C1', 'START'], 1
c.return_spin_first = False; c.dispatch_return_hop()
check('C1 hop still a normal NavigateToPose', c.sent_nav == ['RETURN_C1'] and not c._backup_active)
print('RESULT', 'PASS' if not fails else f'{fails} FAIL')
