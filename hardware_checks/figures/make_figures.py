#!/usr/bin/env python3
"""make_figures.py -- paper figures from the saved map, keepout mask, waypoints
and a recorded run (extract_bag.py output). Writes PDF + PNG into
docs/paper/figures/.

    python3 make_figures.py g5v2_paths.npz

fig_maze   : the maze as the robot sees it (map + keepout mask + waypoints)
fig_paths  : every recorded path over the mask, closest approach marked
fig_live   : one moment of a trial, RViz style (map, mask, laser, plan, robot)
"""
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle
from PIL import Image
from scipy.ndimage import distance_transform_edt

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
CFG = os.path.join(REPO, 'src', 'config')
OUT = os.path.join(REPO, 'docs', 'paper', 'figures')
NAME = 'hardware_room_v2'
ROBOT_R = 0.275          # TIAGo base radius (m)
LASER_X = 0.202          # base_footprint -> base_laser_link (m), from /lab/tf_static
os.makedirs(OUT, exist_ok=True)

plt.rcParams.update({'font.family': 'serif', 'font.size': 7, 'axes.linewidth': 0.5,
                     'xtick.major.width': 0.5, 'ytick.major.width': 0.5, 'savefig.dpi': 300})


def load_grid(yaml_path):
    meta = yaml.safe_load(open(yaml_path))
    img = np.array(Image.open(os.path.join(os.path.dirname(yaml_path), meta['image'])).convert('L'))
    return img, meta['resolution'], meta['origin'][:2]


mapimg, res, org = load_grid(os.path.join(CFG, 'maps', f'{NAME}.yaml'))
mask, mres, morg = load_grid(os.path.join(CFG, 'keepout_masks', f'{NAME}_keepout_mask.yaml'))
assert mres == res and np.allclose(morg, org) and mask.shape == mapimg.shape
H, W = mask.shape
extent = [org[0], org[0] + W * res, org[1], org[1] + H * res]
wp = yaml.safe_load(open(os.path.join(CFG, 'waypoints', f'{NAME}_waypoints.yaml')))
pts = wp['waypoints']
route = ['START'] + wp['corner_sequence'] + ['GOAL']
clear = distance_transform_edt(mask > 0) * res    # same definition as the coordinator


def clearance(x, y):
    c = int((x - org[0]) / res)
    r = H - 1 - int((y - org[1]) / res)
    return clear[r, c] if 0 <= r < H and 0 <= c < W else 0.0


xs = [pts[k]['x'] for k in pts]
ys = [pts[k]['y'] for k in pts]
crop = [min(xs) - 1.3, max(xs) + 1.3, min(ys) - 1.3, max(ys) + 1.3]


def background(ax, map_alpha=1.0):
    # mask: 0 lethal (dark), ramp (amber), 254 free (white)
    m = mask.astype(float)
    rgb = np.ones((H, W, 3))
    leth = m == 0
    ramp = (m > 0) & (m < 250)
    rgb[leth] = (0.80, 0.80, 0.80)
    t = (m[ramp] / 254.0)[:, None]
    rgb[ramp] = (1 - t) * np.array([0.98, 0.78, 0.45]) + t * np.array([1, 1, 1])
    ax.imshow(rgb, extent=extent, origin='upper', interpolation='nearest')
    occ = mapimg < 100
    ov = np.zeros((H, W, 4))
    ov[occ] = (0.1, 0.1, 0.1, map_alpha)
    ax.imshow(ov, extent=extent, origin='upper', interpolation='nearest')
    ax.set_xlim(crop[0], crop[1])
    ax.set_ylim(crop[2], crop[3])
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')


def label_waypoints(ax, stubs=True):
    rx = [pts[k]['x'] for k in route]
    ry = [pts[k]['y'] for k in route]
    ax.plot(rx, ry, ':', color='#2b6cb0', lw=0.6, zorder=3)
    for k in route:
        p = pts[k]
        ax.plot(p['x'], p['y'], 'o', ms=3, color='#2b6cb0', zorder=4)
        ax.annotate(k, (p['x'], p['y']), xytext=(3, 3), textcoords='offset points', fontsize=6,
                    color='#1a365d', zorder=5)
    if stubs:
        for c in wp['corner_sequence']:
            s = pts.get(f'{c}_WRONG')
            if s:
                ax.plot(s['x'], s['y'], 'x', ms=3.5, mew=0.8, color='#c53030', zorder=4)


def save(fig, name):
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(OUT, f'{name}.{ext}'), bbox_inches='tight', pad_inches=0.02)
    plt.close(fig)
    print('wrote', os.path.join(OUT, name + '.pdf'))


# ---------------------------------------------------------------- fig_maze
FIG3, AX3 = plt.subplots(1, 3, figsize=(7.16, 3.0))
fig, ax = plt.subplots(figsize=(3.45, 3.1))
background(ax)
label_waypoints(ax)
ax.plot([], [], 's', color='#cccccc', ms=5, label='keepout (lethal)')
ax.plot([], [], 's', color='#fac773', ms=5, label='cost ramp')
ax.plot([], [], 's', color='#1a1a1a', ms=3, label='mapped obstacles')
ax.plot([], [], 'x', color='#c53030', ms=4, label='dead end stub')
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=2, fontsize=5.5, frameon=False)
save(fig, 'fig_maze')

# ---------------------------------------------------------------- run data
run = np.load(sys.argv[1], allow_pickle=True)
path = run['path']                      # t, x, y, yaw
st_t, st = run['state_t'], run['state']
idx = np.searchsorted(st_t, path[:, 0], side='right') - 1
state_at = np.where(idx >= 0, st[np.maximum(idx, 0)], 'UNKNOWN')
FWD = {'NAVIGATING_TO_DECISION_POINT', 'NAVIGATING_TO_GOAL', 'RECENTERING_BEFORE_GOAL'}
WRONG = {'NAVIGATING_WRONG_BRANCH'}
RET = {'RETURNING_TO_START'}
DRIVE = FWD | WRONG | RET

cl = np.array([clearance(x, y) for x, y in path[:, 1:3]])
drive = np.isin(state_at, list(DRIVE))
i_min = np.flatnonzero(drive)[np.argmin(cl[drive])]
n_trials = int(np.sum((st[:-1] == 'IDLE') & (st[1:] == 'NAVIGATING_TO_DECISION_POINT')))
print(f'trials started in run: {n_trials}; closest approach while driving: centre {cl[i_min]:.2f} m '
      f'(edge {cl[i_min] - ROBOT_R:.2f} m) in {state_at[i_min]}')

# ---------------------------------------------------------------- fig_paths
fig, ax = plt.subplots(figsize=(3.45, 3.1))
background(ax, map_alpha=0.5)


def draw(sel, **kw):
    seg = np.where(sel, 1, 0)
    starts = np.flatnonzero(np.diff(np.r_[0, seg]) == 1)
    ends = np.flatnonzero(np.diff(np.r_[seg, 0]) == -1)
    for a, b in zip(starts, ends):
        if b - a > 2:
            ax.plot(path[a:b + 1, 1], path[a:b + 1, 2], **kw)


draw(np.isin(state_at, list(RET)), color='#718096', lw=0.4, alpha=0.6, zorder=2)
draw(np.isin(state_at, list(FWD)), color='#2b6cb0', lw=0.45, alpha=0.7, zorder=3)
draw(np.isin(state_at, list(WRONG)), color='#c53030', lw=0.6, alpha=0.9, zorder=4)
label_waypoints(ax, stubs=False)
x0, y0 = path[i_min, 1], path[i_min, 2]
ax.add_patch(Circle((x0, y0), ROBOT_R, fill=False, lw=0.7, color='k', zorder=6))
ax.annotate(f'closest: {cl[i_min]:.2f} m\n(centre to boundary)', (x0, y0), xytext=(14, -18),
            textcoords='offset points', fontsize=5.5, arrowprops=dict(arrowstyle='-', lw=0.4), zorder=7)
ax.plot([], [], color='#2b6cb0', lw=1, label='forward legs')
ax.plot([], [], color='#c53030', lw=1, label='wrong turn legs')
ax.plot([], [], color='#718096', lw=1, label='autonomous return')
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=2, fontsize=5.5, frameon=False)
save(fig, 'fig_paths')

# ---------------------------------------------------------------- fig_live
meta = run['scan_meta']
rng = run['scan_ranges']
sst = meta[:, 0]
s_idx = np.searchsorted(st_t, sst, side='right') - 1
cand = np.flatnonzero(np.isin(st[np.maximum(s_idx, 0)], list(WRONG)))
k = cand[len(cand) // 2] if len(cand) else len(sst) // 2
t, x, y, yaw, a0, da = meta[k]
r = rng[k].astype(float)
ang = a0 + da * np.arange(len(r))
ok = np.isfinite(r) & (r > 0.18) & (r < 10)
lx, ly = x + LASER_X * math.cos(yaw), y + LASER_X * math.sin(yaw)
px = lx + r[ok] * np.cos(yaw + ang[ok])
py = ly + r[ok] * np.sin(yaw + ang[ok])
pl_t, pl_xy = run['plan_t'], run['plan_xy']
j = np.searchsorted(pl_t, t) - 1
fig, ax = plt.subplots(figsize=(3.45, 3.1))
background(ax, map_alpha=0.8)
before = (path[:, 0] <= t) & (path[:, 0] > t - 300)
ax.plot(path[before, 1], path[before, 2], color='#2b6cb0', lw=0.5, alpha=0.6, label='path so far')
if j >= 0:
    ax.plot(pl_xy[j][:, 0], pl_xy[j][:, 1], color='#2f855a', lw=0.9, label='Nav2 plan')
ax.plot(px, py, '.', ms=1.2, color='#e53e3e', label='laser returns', zorder=5)
ax.add_patch(Circle((x, y), ROBOT_R, fill=True, fc='#2b6cb0', ec='k', lw=0.5, alpha=0.8, zorder=6))
ax.arrow(x, y, 0.45 * math.cos(yaw), 0.45 * math.sin(yaw), width=0.03, head_width=0.15, color='k', zorder=7)
label_waypoints(ax, stubs=False)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.13), ncol=2, fontsize=5.5, frameon=False, markerscale=4)
save(fig, 'fig_live')
print(f'fig_live moment: state {st[max(s_idx[k], 0)]}, robot at ({x:.2f}, {y:.2f})')

# ---------------------------------------------------------------- combined (paper Fig.)
# Re-draw the three panels side by side for a full-width figure.
import matplotlib.pyplot as _plt
fig, axs = _plt.subplots(1, 3, figsize=(7.16, 3.05))
_plt.close(FIG3)
# (a) maze
ax = axs[0]; background(ax); label_waypoints(ax)
ax.plot([], [], 's', color='#cccccc', ms=5, label='keepout')
ax.plot([], [], 's', color='#fac773', ms=5, label='cost ramp')
ax.plot([], [], 's', color='#1a1a1a', ms=3, label='mapped obstacles')
ax.plot([], [], 'x', color='#c53030', ms=4, label='dead end stub')
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.14), ncol=2, fontsize=5.5, frameon=False)
ax.set_title('(a) maze as the robot sees it', fontsize=7)
# (b) live moment
ax = axs[1]; background(ax, map_alpha=0.8)
ax.plot(path[before, 1], path[before, 2], color='#2b6cb0', lw=0.5, alpha=0.6, label='path so far')
if j >= 0:
    ax.plot(pl_xy[j][:, 0], pl_xy[j][:, 1], color='#2f855a', lw=0.9, label='Nav2 plan')
ax.plot(px, py, '.', ms=1.0, color='#e53e3e', label='laser returns', zorder=5)
ax.add_patch(Circle((x, y), ROBOT_R, fill=True, fc='#2b6cb0', ec='k', lw=0.5, alpha=0.8, zorder=6))
ax.arrow(x, y, 0.45 * math.cos(yaw), 0.45 * math.sin(yaw), width=0.03, head_width=0.15, color='k', zorder=7)
label_waypoints(ax, stubs=False)
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.14), ncol=2, fontsize=5.5, frameon=False, markerscale=4)
ax.set_title('(b) wrong turn at C6, live data', fontsize=7)
ax.set_ylabel('')
# (c) all paths
ax = axs[2]; background(ax, map_alpha=0.5)
draw(np.isin(state_at, list(RET)), color='#718096', lw=0.4, alpha=0.6, zorder=2)
draw(np.isin(state_at, list(FWD)), color='#2b6cb0', lw=0.45, alpha=0.7, zorder=3)
draw(np.isin(state_at, list(WRONG)), color='#c53030', lw=0.6, alpha=0.9, zorder=4)
label_waypoints(ax, stubs=False)
ax.add_patch(Circle((x0, y0), ROBOT_R, fill=False, lw=0.7, color='k', zorder=6))
ax.plot([], [], color='#2b6cb0', lw=1, label='forward legs')
ax.plot([], [], color='#c53030', lw=1, label='wrong turn legs')
ax.plot([], [], color='#718096', lw=1, label='autonomous return')
ax.plot([], [], 'o', mfc='none', mec='k', ms=5, label='closest approach')
ax.legend(loc='upper center', bbox_to_anchor=(0.5, -0.14), ncol=2, fontsize=5.5, frameon=False)
ax.set_title('(c) paths of trials 3 to 10', fontsize=7)
ax.set_ylabel('')
fig.subplots_adjust(wspace=0.18)
save(fig, 'fig_robot_view')
