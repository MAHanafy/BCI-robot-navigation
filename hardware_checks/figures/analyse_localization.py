#!/usr/bin/env python3
"""analyse_localization.py -- where and why localization went wrong in a
recorded session (extract_bag.py output). Read-only.

    python3 analyse_localization.py s223503.npz [--map hardware_room_v2] [--mask hardware_room_v2]

Reports, per trial/return: alignment (clutter-robust, against the given map),
clutter share (laser hits stopped short by unmapped objects), pose jumps (path
steps faster than the robot can drive) and corridor clearance of the estimate.
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, '..', '..'))
sys.path.insert(0, os.path.join(REPO, 'src', 'tiago_bci_experiment', 'container_setup', 'hardware'))
from align_score import MapScorer, laser_pose  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument('run')
ap.add_argument('--map', default='hardware_room_v2')
ap.add_argument('--mask', default='hardware_room_v2')
a = ap.parse_args()

C = os.path.join(REPO, 'src', 'config')
mm = yaml.safe_load(open(f'{C}/maps/{a.map}.yaml'))
img = np.array(Image.open(f'{C}/maps/' + mm['image']).convert('L'))
sc = MapScorer(img < 100, mm['resolution'], mm['origin'][:2])
km = yaml.safe_load(open(f'{C}/keepout_masks/{a.mask}_keepout_mask.yaml'))
mask = np.array(Image.open(f'{C}/keepout_masks/' + km['image']).convert('L'))
clear = distance_transform_edt(mask > 0) * km['resolution']
wps = yaml.safe_load(open(f'{C}/waypoints/hardware_room_v2_waypoints.yaml'))['waypoints']


def clearance(x, y):
    c = int((x - km['origin'][0]) / km['resolution'])
    r = mask.shape[0] - 1 - int((y - km['origin'][1]) / km['resolution'])
    return clear[r, c] if 0 <= r < mask.shape[0] and 0 <= c < mask.shape[1] else 0.0


def near(x, y):
    k = min(wps, key=lambda w: math.hypot(wps[w]['x'] - x, wps[w]['y'] - y))
    return f"{k}({math.hypot(wps[k]['x'] - x, wps[k]['y'] - y):.1f}m)"


D = np.load(a.run, allow_pickle=True)
P, st_t, st = D['path'], D['state_t'], D['state']
M, R = D['scan_meta'], D['scan_ranges']
t0 = P[0, 0]
DRV = {'NAVIGATING_TO_DECISION_POINT', 'NAVIGATING_WRONG_BRANCH', 'NAVIGATING_TO_GOAL',
       'RETURNING_TO_START', 'RECENTERING_BEFORE_GOAL'}

# segments: trials (IDLE -> ... -> TRIAL_COMPLETE/ABORTED) and returns
segs, cur = [], None
for t, s in zip(st_t, st):
    if s == 'NAVIGATING_TO_DECISION_POINT' and (cur is None or cur[0] != 'trial'):
        cur = ['trial', t, None]; segs.append(cur)
    elif s == 'RETURNING_TO_START' and (cur is None or cur[0] != 'return'):
        cur = ['return', t, None]; segs.append(cur)
    if cur is not None and s in ('TRIAL_COMPLETE', 'ABORTED', 'TRIAL_FAILED', 'IDLE'):
        if cur[2] is None:
            cur[2] = t
        if s in ('ABORTED', 'TRIAL_FAILED'):
            cur.append(s)
for sg in segs:
    if sg[2] is None:
        sg[2] = P[-1, 0]

# per-scan scores
rows = []
for k in range(len(M)):
    t, x, y, yaw, a0, da = M[k]
    r = sc.score(*laser_pose(x, y, yaw), R[k], a0, da)
    rows.append((t, x, y, r['score'], r['short'] / max(r['beams'], 1) * 100, r['long']))
rows = np.array(rows)

# pose jumps: 0.1 s path steps well above what the base can drive (0.25 m/s, 0.6 rad/s)
step = np.hypot(np.diff(P[:, 1]), np.diff(P[:, 2]))
dt = np.maximum(np.diff(P[:, 0]), 1e-3)
dyaw = np.abs(np.degrees(np.arctan2(np.sin(np.diff(P[:, 3])), np.cos(np.diff(P[:, 3])))))
jump = np.flatnonzero((step > 0.08 + 0.3 * dt) | (dyaw > 6 + 40 * dt))

print(f'== {os.path.basename(a.run)} vs map {a.map}: {len(segs)} segments')
for sg in segs:
    kind, ta, tb = sg[0], sg[1], sg[2]
    end = sg[3] if len(sg) > 3 else 'ok'
    sel = (rows[:, 0] >= ta) & (rows[:, 0] <= tb)
    if not sel.any():
        continue
    sco, clut = rows[sel, 3], rows[sel, 4]
    pm = (P[:, 0] >= ta) & (P[:, 0] <= tb)
    cl = np.array([clearance(x, y) for x, y in P[pm, 1:3]])
    j = [i for i in jump if ta <= P[i, 0] <= tb]
    worst = np.nanargmin(sco)
    wt, wx, wy = rows[sel][worst, :3]
    print(f'  {kind:6s} t={ta - t0:6.0f}..{tb - t0:6.0f}s  end={end:8s} align median {np.nanmedian(sco):3.0f}% '
          f'min {np.nanmin(sco):3.0f}% at t={wt - t0:4.0f}s near {near(wx, wy)}; clutter {np.median(clut):3.0f}% of beams; '
          f'min centre clearance {cl.min():.2f} m; pose jumps {len(j)}'
          + (f" (largest {max(step[i] for i in j):.2f} m at t={P[j[int(np.argmax([step[i] for i in j]))], 0] - t0:.0f}s "
             f"near {near(*P[j[int(np.argmax([step[i] for i in j]))], 1:3])})" if j else ''))
    # first sustained drop below 50% for >= 3 s
    bad = (sco < 50).astype(int)
    run = 0
    for i, b in enumerate(bad):
        run = run + 1 if b else 0
        if run == 3:
            t3, x3, y3 = rows[sel][i, :3]
            print(f'           first 3 s below 50% ends at t={t3 - t0:.0f}s near {near(x3, y3)}')
            break
