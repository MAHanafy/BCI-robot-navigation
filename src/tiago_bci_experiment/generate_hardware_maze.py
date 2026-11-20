#!/usr/bin/env python3
"""
generate_hardware_maze.py -- build the keepout mask and waypoints for the
REAL taped maze from points recorded with the robot itself
(container_setup/hardware/record_tape_points.py).

Inputs
  hardware_checks/tape_points.yaml   START, C1..C6, GOAL (map frame)
  src/config/maps/hardware_room.yaml the saved map (frame, size, origin)

Outputs
  src/config/keepout_masks/hardware_room_keepout_mask.{png,yaml}
  src/config/waypoints/hardware_room_waypoints.yaml

How it differs from generate_six_corner_maze.py (the sim maze)
  * Geometry comes from the recorded tape, not the reference drawing. The
    real layout (2026-11-07) is the MIRROR of the drawing (turns R,R,L,L,R,R)
    with longer, unequal legs; turn_directions are derived from it.
  * Corridors are drawn as ROTATED rectangles. The real maze sits ~8 deg off
    the map axes, and mask_generator.draw_corridor_segment draws
    axis-aligned bounding boxes only, which would widen tilted corridors.
  * Mask covers the whole map with the map's own origin/resolution, so
    alignment is exact by construction.
  * Wrong-turn dead-end stubs: 1.5 m like the sim, shortened (down to
    0.1 m, as the sim's C3/C5) wherever a full stub would come within
    STUB_GAP of another corridor (and merge with it) or of anything
    occupied in the real map. The first run had the C1, C2 and C4 stubs
    running into the roped boundary's posts.

Kept identical to the sim maze: 60 in (1.524 m) corridor, square corner
caps, the 0.55 m soft cost ramp (mask_generator.bake_inflation_gradient),
waypoint yaw = arrival heading, and the waypoints-file structure the
coordinator's multi-decision mode reads.
"""
import math
import os
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw
from scipy.ndimage import binary_dilation, distance_transform_edt

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from mask_generator import bake_inflation_gradient  # noqa: E402

WS = '/home/user/exchange/tiago_ws'
import os as _os
# HW_MAZE_NAME selects a map version (2026-11-08: hardware_room_v2, re-mapped
# both directions); its tape points are hardware_checks/tape_points_v2.yaml.
NAME = _os.environ.get('HW_MAZE_NAME', 'hardware_room')
_SUFFIX = NAME[len('hardware_room'):]          # '' or '_v2'
POINTS = f'{WS}/hardware_checks/tape_points{_SUFFIX}.yaml'
MAP_YAML = f'{WS}/src/config/maps/{NAME}.yaml'
MASK_DIR = f'{WS}/src/config/keepout_masks'
WP_DIR = f'{WS}/src/config/waypoints'

CORRIDOR_W = 1.524      # 60 in, as the drawing and the sim maze
FULL_STUB = 1.5         # wrong-turn dead end, as the sim maze
MIN_STUB = 0.1
STUB_GAP = 0.30         # keep a stub at least this far from any other corridor
RAMP_W = 0.55           # soft cost ramp, as every sim maze
# How far the corridor continues past START / GOAL (m). Default = half the
# corridor width (square cap), as before. 2026-11-19: a desk sits ~0.6-0.8 m
# past START just outside the rope, inside the old 0.76 m cap, so the v2 maze
# is generated with HW_START_CAP=0.45 (room for the 0.275 m base on START plus
# its turn, nothing beyond).
START_CAP = float(_os.environ.get('HW_START_CAP', CORRIDOR_W / 2))
GOAL_CAP = float(_os.environ.get('HW_GOAL_CAP', CORRIDOR_W / 2))
SEQ = ['START', 'C1', 'C2', 'C3', 'C4', 'C5', 'C6', 'GOAL']
CORNERS = SEQ[1:7]


def unit(a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = math.hypot(dx, dy)
    return dx / n, dy / n


def main():
    pts_all = yaml.safe_load(open(POINTS))['points']
    missing = [k for k in SEQ if k not in pts_all]
    if missing:
        sys.exit(f'missing recorded points: {missing}')
    P = {k: (float(pts_all[k]['x']), float(pts_all[k]['y'])) for k in SEQ}

    m = yaml.safe_load(open(MAP_YAML))
    res = float(m['resolution'])
    ox, oy = float(m['origin'][0]), float(m['origin'][1])
    occ_img = Image.open(os.path.join(os.path.dirname(MAP_YAML), m['image']))
    W, H = occ_img.size
    occupied = np.array(occ_img) < 100          # dark = occupied in the saved map

    def px(x, y):
        return ((x - ox) / res, H - 1 - (y - oy) / res)

    def rect_mask(a, b, hw, cap_a=True, cap_b=True):
        u = unit(a, b)
        n = (-u[1], u[0])
        # cap_a / cap_b: True = square cap (hw), False = none, a number = that length (m)
        ca = hw if cap_a is True else (0.0 if cap_a is False else float(cap_a))
        cb = hw if cap_b is True else (0.0 if cap_b is False else float(cap_b))
        a2 = (a[0] - u[0] * ca, a[1] - u[1] * ca)
        b2 = (b[0] + u[0] * cb, b[1] + u[1] * cb)
        poly = [px(a2[0] + n[0] * hw, a2[1] + n[1] * hw), px(b2[0] + n[0] * hw, b2[1] + n[1] * hw),
                px(b2[0] - n[0] * hw, b2[1] - n[1] * hw), px(a2[0] - n[0] * hw, a2[1] - n[1] * hw)]
        img = Image.new('L', (W, H), 0)
        ImageDraw.Draw(img).polygon(poly, fill=1)
        return np.array(img, dtype=bool)

    hw = CORRIDOR_W / 2
    seg_masks = {(a, b): rect_mask(P[a], P[b], hw) for a, b in zip(SEQ, SEQ[1:])}

    gap_px = int(round(STUB_GAP / res))
    occupied_near = binary_dilation(occupied, iterations=gap_px)

    # Turn directions + wrong-turn stubs.
    turns, stubs = {}, {}
    placed = dict(seg_masks)
    for i, c in enumerate(CORNERS, start=1):
        prev, nxt = SEQ[i - 1], SEQ[i + 1]
        ui, uo = unit(P[prev], P[c]), unit(P[c], P[nxt])
        cross = ui[0] * uo[1] - ui[1] * uo[0]
        turns[c] = 'LEFT' if cross > 0 else 'RIGHT'
        w = (-uo[0], -uo[1])                       # wrong way = opposite of the correct exit
        others = np.zeros((H, W), bool)
        for key, mk in placed.items():
            if c not in key:                       # ignore this corner's own two legs (and own stub)
                others |= mk
        others = binary_dilation(others, iterations=gap_px) | occupied_near
        L = FULL_STUB
        while True:
            end = (P[c][0] + w[0] * L, P[c][1] + w[1] * L)
            sm = rect_mask(P[c], end, hw, cap_a=False)
            if not (sm & others).any() or L <= MIN_STUB + 1e-9:
                break
            L = round(max(MIN_STUB, L - 0.05), 3)
        stubs[c] = (end, L, math.atan2(w[1], w[0]), bool((sm & others).any()))
        placed[(c, f'{c}_WRONG')] = sm

    free = np.zeros((H, W), bool)
    for mk in placed.values():
        free |= mk

    def end_cut(end, toward, cap):
        """Cells beyond `end` (away from `toward`) farther than `cap`: removed so
        the corridor stops `cap` m past the end mark. Only that region changes."""
        u = unit(toward, end)                              # pointing out of the corridor end
        a = (end[0] + u[0] * cap, end[1] + u[1] * cap)
        b = (end[0] + u[0] * (hw + 1.0), end[1] + u[1] * (hw + 1.0))
        return rect_mask(a, b, hw + 0.5, cap_a=False, cap_b=False)

    def others_than(seg):
        o = np.zeros((H, W), bool)
        for key, mk in placed.items():
            if key != seg:
                o |= mk
        return o

    # Trim only the end leg's own cells: the cut rectangle is wider than the
    # corridor and must not clip a neighbouring corridor (it clipped the corner
    # of the C3 dead end on the first try, 2026-11-19).
    if START_CAP < hw:
        free &= ~(end_cut(P['START'], P['C1'], START_CAP) & ~others_than(('START', 'C1')))
    if GOAL_CAP < hw:
        free &= ~(end_cut(P['GOAL'], P['C6'], GOAL_CAP) & ~others_than(('C6', 'GOAL')))
    mask = np.where(free, 254, 0).astype(np.uint8)
    mask = bake_inflation_gradient(mask, res, gradient_width_m=RAMP_W)

    os.makedirs(MASK_DIR, exist_ok=True)
    png = f'{MASK_DIR}/{NAME}_keepout_mask.png'
    Image.fromarray(mask).save(png)
    with open(f'{MASK_DIR}/{NAME}_keepout_mask.yaml', 'w') as f:
        yaml.safe_dump({'image': os.path.basename(png), 'mode': 'scale', 'resolution': res,
                        'origin': [ox, oy, 0.0], 'negate': 0,
                        'occupied_thresh': 0.65, 'free_thresh': 0.25}, f, sort_keys=False)

    def pose(xy, yaw):
        return {'x': round(xy[0], 4), 'y': round(xy[1], 4), 'yaw': round(yaw, 5), 'z': 0.0}

    wps = {'START': pose(P['START'], math.atan2(*reversed(unit(P['START'], P['C1']))))}
    for i, c in enumerate(CORNERS, start=1):
        wps[c] = pose(P[c], math.atan2(*reversed(unit(P[SEQ[i - 1]], P[c]))))
        end, L, yaw, _ = stubs[c]
        wps[f'{c}_WRONG'] = pose(end, yaw)
    wps['GOAL'] = pose(P['GOAL'], math.atan2(*reversed(unit(P['C6'], P['GOAL']))))
    with open(f'{WP_DIR}/{NAME}_waypoints.yaml', 'w') as f:
        f.write('# Generated by generate_hardware_maze.py from hardware_checks/tape_points.yaml\n'
                f'# (robot-recorded tape positions, map frame of {NAME}.yaml).\n')
        yaml.safe_dump({'corner_sequence': CORNERS, 'turn_directions': turns, 'waypoints': wps},
                       f, sort_keys=False)

    # Report: corridor clearance from obstacles in the real map.
    dist_to_obstacle = distance_transform_edt(~occupied) * res
    corr_clear = float(dist_to_obstacle[free].min()) if free.any() else float('nan')
    in_corr_obst = int((occupied & free).sum())
    main = np.zeros((H, W), bool)
    for mk in seg_masks.values():
        main |= mk
    in_main_obst = int((occupied & main).sum())
    legs = [round(math.hypot(P[b][0] - P[a][0], P[b][1] - P[a][1]), 2) for a, b in zip(SEQ, SEQ[1:])]
    print(f'mask  -> {png}  ({W}x{H} @ {res} m, origin {ox}, {oy})')
    print(f'waypoints -> {WP_DIR}/{NAME}_waypoints.yaml')
    print(f'corridor continues {START_CAP:.2f} m past START and {GOAL_CAP:.2f} m past GOAL')
    print('turns:', ' '.join(f'{c}:{turns[c][0]}' for c in CORNERS))
    print('legs (m):', legs)
    print('wrong-turn stubs (m):', ' '.join(f"{c}:{stubs[c][1]:.2f}{'!' if stubs[c][3] else ''}" for c in CORNERS))
    print(f'occupied map cells inside the corridor: {in_corr_obst} (main path: {in_main_obst}); '
          f'closest mapped obstacle to any corridor cell: {corr_clear:.2f} m')
    for c in CORNERS:
        if stubs[c][3]:
            print(f'  WARNING: {c} stub still touches another corridor at the minimum length')


if __name__ == '__main__':
    main()
