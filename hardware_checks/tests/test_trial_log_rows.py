#!/usr/bin/env python3
"""test_trial_log_rows.py -- code review C-1 and D-1, without ROS running.

C-1: a trial row is written only while a trial is running. CANCEL after a
     trial finished, or while returning to START, must not add an ABORTED row
     (session_results.py used to count that as a cancelled trial).
D-1: trial logs go to <workspace>/trial_logs, outside install/, and the
     results script reads both that folder and the old one, counting a file
     present in both only once.

    python3 test_trial_log_rows.py
"""
import csv
import importlib.util
import os
import sys
import tempfile
import time
import types

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src'))
sys.path.insert(0, os.path.join(REPO, 'hardware_checks', 'analysis'))

from tiago_bci_experiment.experiment_coordinator import ExperimentCoordinator, ExperimentState  # noqa: E402
import session_results as sr  # noqa: E402


class Log:
    def info(self, m):
        pass
    warn = warning = error = debug = info


def coordinator(log_dir):
    c = ExperimentCoordinator.__new__(ExperimentCoordinator)
    c.get_logger = lambda: Log()
    c.pub_state = types.SimpleNamespace(publish=lambda m: None)
    c.session_id, c.participant_id, c.log_dir = 'HW_TEST', 'KB01', log_dir
    c.multi_decision_mode = True
    c.state = ExperimentState.IDLE
    for k in ('map_version', 'mask_version', 'waypoint_set_version', 'coordinator_software_version',
              'classifier_model_version', 'robot_start_pose_str', 'decision_point_name'):
        setattr(c, k, 'x')
    c.target_direction, c.selected_direction, c.decision_confidence = 'N/A', 'NONE', 0.0
    c.trial_start_time = time.time()
    c.p1_reach_time = c.decision_window_start_time = c.decision_received_time = 0.0
    c.branch_goal_sent_time = c.branch_goal_result_time = 0.0
    c.cancel_event = 'NONE'
    c.trial_min_clearance_m, c.trial_max_covariance = float('inf'), 0.0
    c.localization_warning_threshold = 5.0
    c.trial_max_recoveries = c.trial_recovery_count = 0
    c.attempt_number, c.trial_count, c.current_trial_id = 1, 0, 0
    c._held_goal, c._current_goal_handle = None, None
    c._nav_goal_generation, c._spin_active, c._backup_active = 0, False, False
    c._trial_active = False                     # as in __init__
    c.init_logger()
    return c


def start_trial(c):
    """The parts of start_new_trial that matter here (it also sends a goal)."""
    c.trial_count += 1
    c.current_trial_id = c.trial_count
    c._trial_active = True
    c.cancel_event = 'NONE'
    c.state = ExperimentState.NAVIGATING_TO_DECISION_POINT


def finish_trial(c):
    """Same order as the coordinator's NAVIGATING_TO_GOAL success branch."""
    c.set_state(ExperimentState.TRIAL_COMPLETE)
    c.log_trial_result('SUCCESS', 'Reached final GOAL')


def cancel(c):
    c.control_cmd_callback(types.SimpleNamespace(data='CANCEL'))


def rows(c):
    with open(c.log_csv_file) as f:
        return list(csv.DictReader(f))


def main():
    with tempfile.TemporaryDirectory() as d:
        # 1. c after a finished trial: no extra row
        c = coordinator(d)
        start_trial(c)
        finish_trial(c)
        cancel(c)
        r = rows(c)
        assert [x['nav_result'] for x in r] == ['SUCCESS'], r
        assert c.state == ExperimentState.ABORTED      # the robot is still stopped
        print('  ok: CANCEL after a finished trial writes no row')

        # 2. cancel the return to START: completed trial stays completed, not cancelled
        start_trial(c)
        finish_trial(c)
        c.state = ExperimentState.RETURNING_TO_START
        cancel(c)
        s = sr.summarize(rows(c), [])
        assert s['completed'] == 2 and s['cancelled'] == 0 and s['aborted'] == 0, s
        print('  ok: cancelling the return to START leaves the trial completed (cancelled 0)')

        # 3. a navigation failure on the way home: no row either
        c.state = ExperimentState.RETURNING_TO_START
        c.abort_current_trial(reason='Navigation failed on goal HOP_3')
        assert len(rows(c)) == 2
        print('  ok: a failed return hop writes no trial row')

        # 4. c during a trial: exactly one ABORTED row, counted as cancelled
        start_trial(c)
        cancel(c)
        cancel(c)                                   # pressing c twice still writes one row
        r = [x for x in rows(c) if x['trial_id'] == '3']
        assert [x['nav_result'] for x in r] == ['ABORTED'], r
        s = sr.summarize(rows(c), [])
        assert s['trials'] == 3 and s['completed'] == 2 and s['cancelled'] == 1, s
        print('  ok: CANCEL during a trial writes one ABORTED row')

        # 5. a navigation failure during a trial still aborts and logs it
        start_trial(c)
        c.abort_current_trial(reason='Navigation failed on goal C2')
        r = [x for x in rows(c) if x['trial_id'] == '4']
        assert [x['nav_result'] for x in r] == ['ABORTED'] and r[0]['cancel_or_estop_event'] == 'NONE', r
        print('  ok: a failure during a trial is still logged as ABORTED')

    # D-1: log folder outside install/
    spec = importlib.util.spec_from_file_location('exp_launch', os.path.join(REPO, 'src', 'launch', 'experiment.launch.py'))
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    os.environ.pop('TIAGO_TRIAL_LOGS', None)
    pkg = '/ws/install/tiago_bci_experiment/share/tiago_bci_experiment'
    assert launch.trial_log_dir(pkg) == '/ws/trial_logs', launch.trial_log_dir(pkg)
    os.environ['TIAGO_TRIAL_LOGS'] = '/data/trials'
    assert launch.trial_log_dir(pkg) == '/data/trials'
    os.environ.pop('TIAGO_TRIAL_LOGS')
    print('  ok: trial logs go to <workspace>/trial_logs (TIAGO_TRIAL_LOGS overrides)')

    with tempfile.TemporaryDirectory() as d:
        new, old = os.path.join(d, 'trial_logs'), os.path.join(d, 'old')
        os.makedirs(new)
        os.makedirs(old)
        for folder, name in ((old, 'trial_log_HW_a.csv'), (old, 'trial_log_HW_b.csv'), (new, 'trial_log_HW_b.csv'),
                             (new, 'trial_log_HW_c.csv')):
            open(os.path.join(folder, name), 'w').close()
        sr.LOGS = [os.path.join(new, 'trial_log_HW_*.csv'), os.path.join(old, 'trial_log_HW_*.csv')]
        got = sorted(os.path.relpath(p, d) for p in sr.default_logs())
        assert got == ['old/trial_log_HW_a.csv', 'trial_logs/trial_log_HW_b.csv', 'trial_logs/trial_log_HW_c.csv'], got
        print('  ok: results script reads both folders; a file in both counts once')

    print('test_trial_log_rows: all checks passed')


if __name__ == '__main__':
    main()
