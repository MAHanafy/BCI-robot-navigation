#!/usr/bin/env python3
"""session_results.py -- per-participant results for the paper, from the
coordinator's trial logs (and, optionally, the BCI events logs). Read-only.

    python3 session_results.py                          # all robot trial logs
    python3 session_results.py --participant S01 S02 S03
    python3 session_results.py --logs path/to/trial_log_*.csv --events path/to/*_events.csv

Definitions (match the paper's Methods):
  BCI decision       an accepted decision not made by the keyboard operator
                     (coordinator notes "[decided by KEYBOARD...]" mark operator answers)
  first-try accuracy share of corners whose FIRST accepted BCI decision was correct
  BCI accuracy       share of all accepted BCI decisions that were correct
  decision time      window opening -> accepted decision (coordinator decision_latency_sec)
  handovers          corners finished by the operator (3-wrong rule, or a stuck decoder)
  rejected           decisions below the confidence gate (from the events logs only)
  min clearance      robot centre to nearest keepout cell (coordinator log), minimum
Writes a Markdown table to stdout plus results_<time>.csv and results_<time>_table.tex next to this script.
"""
import argparse
import csv
import glob
import os
import statistics
import time
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
# Trial logs moved out of install/ (2026-12-31, code review D-1); the old folder is still
# read so sessions recorded before the move keep showing up.
LOG_DIRS = [os.environ.get('TIAGO_TRIAL_LOGS') or os.path.join(REPO, 'trial_logs'),
            os.path.join(REPO, 'install', 'tiago_bci_experiment', 'share', 'tiago_bci_experiment', 'logs')]
LOGS = [os.path.join(d, 'trial_log_HW_*.csv') for d in LOG_DIRS]


def default_logs():
    """All robot trial logs; a file present in both folders (copied over) counts once."""
    found = {}
    for g in LOGS:
        for p in glob.glob(g):
            found.setdefault(os.path.basename(p), p)
    return sorted(found.values())
EVENTS = os.path.join(REPO, 'bci_data', '*', '*_events.csv')
OPERATOR = ('KEYBOARD', 'KEYBOARD_OPERATOR')


def fnum(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def load_rows(paths):
    rows = []
    for p in paths:
        with open(p, newline='') as f:
            for r in csv.DictReader(f):
                r['_file'] = os.path.basename(p)
                rows.append(r)
    return rows


def decided_by(r):
    n = r.get('notes', '')
    if '[decided by ' in n:
        return n.split('[decided by ', 1)[1].split(']', 1)[0]
    return ''


def summarize(rows, events):
    trials = defaultdict(list)
    for r in rows:
        trials[(r['session_id'], r['trial_id'])].append(r)
    out = dict(trials=len(trials), completed=0, aborted=0, cancelled=0, bci=0, bci_ok=0, corners=0,
               first_ok=0, operator=0, wrong=0, lat=[], dur=[], clear=[])
    for key, tr in trials.items():
        final = [r for r in tr if r['state'] in ('TRIAL_COMPLETE', 'TRIAL_FAILED', 'ABORTED')]
        if any(r['state'] == 'TRIAL_COMPLETE' for r in final):
            out['completed'] += 1
            out['dur'] += [fnum(r['total_trial_duration_sec']) for r in final if r['state'] == 'TRIAL_COMPLETE']
        elif final:
            out['aborted'] += 1
        if any(r.get('cancel_or_estop_event', 'NONE') not in ('', 'NONE') for r in tr):
            out['cancelled'] += 1
        out['clear'] += [c for c in (fnum(r['minimum_boundary_clearance_m']) for r in tr) if c is not None]
        decisions = [r for r in tr if r['nav_result'] in ('SUCCESS', 'WRONG_TURN')
                     and not r.get('notes', '').startswith('Reached final GOAL') and r['state'] != 'TRIAL_COMPLETE']
        seen = set()
        for r in decisions:
            who = decided_by(r)
            ok = r['selected_direction'] == r['target_direction']
            if who in OPERATOR:
                out['operator'] += 1
                continue
            out['bci'] += 1
            out['bci_ok'] += ok
            out['wrong'] += not ok
            lat = fnum(r['decision_latency_sec'])
            if lat is not None and lat >= 0:
                out['lat'].append(lat)
            if r['decision_point'] not in seen:
                seen.add(r['decision_point'])
                out['corners'] += 1
                out['first_ok'] += ok
    out['rejected'] = sum(1 for e in events if e.get('outcome', '').startswith('rejected'))
    out['handovers'] = sum(1 for e in events if e.get('outcome') == 'max_wrong')
    return out


def pct(a, b):
    return f'{100 * a / b:.1f}' if b else '--'


def med(x):
    return f'{statistics.median(x):.1f}' if x else '--'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--logs', nargs='*', default=None, help='trial_log CSVs (default: all robot logs)')
    ap.add_argument('--events', nargs='*', default=None, help='BCI events CSVs (default: bci_data/*/)')
    ap.add_argument('--participant', nargs='*', default=None, help='participant codes to include (default: all)')
    a = ap.parse_args()

    rows = load_rows(a.logs if a.logs else default_logs())
    ev_paths = a.events if a.events is not None else sorted(glob.glob(EVENTS))
    events = defaultdict(list)
    for p in ev_paths:
        subj = os.path.basename(os.path.dirname(p))
        with open(p, newline='') as f:
            events[subj] += list(csv.DictReader(f))

    by = defaultdict(list)
    for r in rows:
        by[r.get('participant_id', '?')].append(r)
    names = a.participant or sorted(by)
    res = {n: summarize(by.get(n, []), events.get(n, [])) for n in names}

    cols = ['Participant', 'Trials (done/started)', 'First-try acc. %', 'BCI acc. %', 'BCI decisions',
            'Wrong turns', 'Operator answers', 'Rejected (gate)', 'Median decision s', 'Median trial s',
            'Min clearance m', 'Cancelled']
    lines = ['| ' + ' | '.join(cols) + ' |', '|' + '---|' * len(cols)]
    table = []
    for n, s in res.items():
        vals = [n, f"{s['completed']}/{s['trials']}", pct(s['first_ok'], s['corners']), pct(s['bci_ok'], s['bci']),
                str(s['bci']), str(s['wrong']), str(s['operator']), str(s['rejected']), med(s['lat']),
                med([d for d in s['dur'] if d]), f"{min(s['clear']):.2f}" if s['clear'] else '--', str(s['cancelled'])]
        table.append(vals)
        lines.append('| ' + ' | '.join(vals) + ' |')
    print('\n'.join(lines))

    stamp = time.strftime('%Y%m%d_%H%M%S')
    with open(os.path.join(HERE, f'results_{stamp}.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows(table)
    tex = ['% Rows for the participant table (paste into Overleaf). Generated ' + stamp]
    for row_name, idx in [('Trials completed', 1), ('First-try accuracy (\\%)', 2), ('BCI accuracy (\\%)', 3),
                          ('Wrong turns', 5), ('Operator answers', 6), ('Rejected by gate', 7),
                          ('Median decision time (s)', 8), ('Median trial time (s)', 9), ('Min.\\ centre clearance (m)', 10)]:
        tex.append(row_name + ' & ' + ' & '.join(v[idx] for v in table) + ' \\\\')
    with open(os.path.join(HERE, f'results_{stamp}_table.tex'), 'w') as f:
        f.write('\n'.join(tex) + '\n')
    print(f'\nwrote results_{stamp}.csv and results_{stamp}_table.tex in {HERE}')


if __name__ == '__main__':
    main()
