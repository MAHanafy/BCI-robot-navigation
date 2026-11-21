#!/usr/bin/env python3
"""
Generates the "Six-Corner TIAGo Maze" (source: Tiago Reference
Material/TIAGo_Six_Corner_Maze_Preview.png, a 250in x 350in / 6.35m x
8.89m room, 60in / 1.524m clear corridor, 39.5in / 1.0m nominal perimeter
clearance, turn sequence L-L-R-R-L-L).

Unlike large_maze_map (one decision point, two symmetric branches), this
maze is a single serpentine path with SIX sequential decision points (one
per corner: C1..C6). Per 2026-09-11 clarification: each corner has a real
right/wrong choice -- the wrong direction is a physical dead-end the robot
actually drives into and must be corrected out of with another decision,
not an instantly-rejected one like the old single-decision design. This
generator builds both the true-path corridor AND a short dead-end stub in
the wrong direction at every corner, so a future coordinator can dispatch
a real Nav2 goal down whichever branch the (mock or real) BCI picks.

IMPORTANT GEOMETRIC FINDING (worth reading before changing any constant
below): the room's own specified dimensions leave very little slack.
Budget: 350in total height - 2x39.5in perimeter clearance = 271in for 4
rows of 60in corridor + 3 inter-row gaps => only ~10.3in (0.268m) of
actual wall between adjacent parallel corridor rows.

large_maze_map needed an extra square "turn pocket" beyond each segment's
own padding to prevent a corner-clipping wedge bug there (see the
large-maze navigation-timeout section of docs/protocols/phase_test_protocols.md).
A first version of this generator copied that pocket here too -- DON'T
re-add it without re-deriving this arithmetic. Direct pixel-level
verification (dump the mask array, scan a column through all four rows)
showed the pocket's omnidirectional reach ate the entire 0.268m inter-row
gap down to ~0.068m of intended buffer at every corner, and integer pixel
rounding at 0.05m/px (`world_to_map_pixel`'s plain `int()` truncation)
erased even that, silently bridging all four rows into one open area --
confirmed by scanning a full column of the generated mask and finding it
FREE continuously from below row 1 to above row 4, with no wall in
between at all. Root cause traced (also verified by hand for corner C3):
for this maze's simple two-segment 90-degree corners, `draw_corridor_segment`'s
own bounding-box padding on EACH segment already fully covers the inside
of the turn with no notch (the horizontal segment's rectangle already
spans the full corridor width for its entire, very wide x-range, which
already includes the vertical segment's x-range at the shared vertex, and
vice versa) -- unlike whatever geometry actually caused large_maze_map's
notch bug, there is no gap here for a pocket to need to fill in the first
place. So: no turn pockets in this generator at all.

Two of the six corners (C3, C5) still have their wrong-direction dead-end
stub pointing straight at the adjacent row below (C1, C2, C4, C6's wrong
direction points into open room margin instead). Their stub length
(SHORT_STUB) still has to stay well under the 0.268m gap for the same
pixel-rounding reason -- set to 0.1m here, leaving a verified ~3-pixel
real buffer (checked numerically after generation, not just by hand).
THIS MEANS THE MAZE IS NOT SYMMETRIC IN WRONG-DIRECTION TRAVEL DISTANCE --
flagged here and in the handoff report, not hidden. If SHORT_STUB is ever
increased, re-run the numeric column-scan check (see the session/git
history of this file for the exact script) before trusting the result.
"""
import os, sys
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, "/home/user/exchange/tiago_ws/src/tiago_bci_experiment")
from mask_generator import world_to_map_pixel, draw_corridor_segment, save_yaml, bake_inflation_gradient

RES = 0.05
CORRIDOR_W = 1.524          # 60in, per the reference drawing
PERIMETER_CLEARANCE = 1.0   # 39.5in (39.37in exactly; rounded)
SIZE_X_M = 6.35             # 250in
SIZE_Y_M = 8.9               # 350in (8.89m exact; rounded up 1cm to land on a clean pixel count)
WIDTH_PX = int(SIZE_X_M / RES)   # 127
HEIGHT_PX = int(SIZE_Y_M / RES)  # 178

# See module docstring: no turn pocket at all in this generator (the base
# segment padding already covers every corner's inside turn with no
# notch, verified by hand for this maze's geometry -- unlike
# large_maze_map, adding one here only ate the inter-row gap for no
# benefit).
FULL_STUB = 1.5   # wrong-direction dead-end length at C1, C2, C4, C6
SHORT_STUB = 0.1  # wrong-direction dead-end length at C3, C5 (room-constrained;
                  # verified numerically post-generation to leave a real,
                  # multi-pixel gap to the adjacent row -- see docstring)

MAPS_DIR = "/home/user/exchange/tiago_ws/src/config/maps"
MASKS_DIR = "/home/user/exchange/tiago_ws/src/config/keepout_masks"
WP_DIR = "/home/user/exchange/tiago_ws/src/config/waypoints"

# --- Node layout ---
# Two columns (x_left/x_right) x four rows (y1..y4), matching the
# drawing's serpentine connectivity exactly:
#   START(x_left,y1) -> C1(x_right,y1) -> C2(x_right,y2) -> C3(x_left,y2)
#   -> C4(x_left,y3) -> C5(x_right,y3) -> C6(x_right,y4) -> GOAL(x_left,y4)
# Shifted so START sits at world (0,0) -- matching this project's existing
# convention (large_maze_map's START is also (0,0)) so the robot's Gazebo
# spawn point and a simple /initialpose at (0,0,0) line up with no extra
# offset math needed at launch time.
x_left_abs = PERIMETER_CLEARANCE + CORRIDOR_W / 2.0
x_right_abs = SIZE_X_M - PERIMETER_CLEARANCE - CORRIDOR_W / 2.0
y1_abs = PERIMETER_CLEARANCE + CORRIDOR_W / 2.0
y4_abs = SIZE_Y_M - PERIMETER_CLEARANCE - CORRIDOR_W / 2.0
row_gap = (y4_abs - y1_abs) / 3.0
y2_abs = y1_abs + row_gap
y3_abs = y2_abs + row_gap

DX = x_right_abs - x_left_abs
DY1 = y2_abs - y1_abs
DY2 = y3_abs - y1_abs
DY3 = y4_abs - y1_abs

ORIGIN = [-x_left_abs, -y1_abs, 0.0]

START = (0.0, 0.0)
C1 = (DX, 0.0)
C2 = (DX, DY1)
C3 = (0.0, DY1)
C4 = (0.0, DY2)
C5 = (DX, DY2)
C6 = (DX, DY3)
GOAL = (0.0, DY3)

# Wrong-direction dead-end endpoints (see docstring for stub lengths).
C1_WRONG = (C1[0], C1[1] - FULL_STUB)
C2_WRONG = (C2[0] + FULL_STUB, C2[1])
C3_WRONG = (C3[0], C3[1] - SHORT_STUB)
C4_WRONG = (C4[0] - FULL_STUB, C4[1])
C5_WRONG = (C5[0], C5[1] - SHORT_STUB)
C6_WRONG = (C6[0] + FULL_STUB, C6[1])


def main():
    os.makedirs(MAPS_DIR, exist_ok=True)
    os.makedirs(MASKS_DIR, exist_ok=True)
    os.makedirs(WP_DIR, exist_ok=True)

    # --- 1. Base map: open room, border walls only (no landmark pillars --
    # this room is much smaller/denser than large_maze_map, closer in
    # scale to the original maze_map T-junction which never needed them). ---
    map_arr = np.full((HEIGHT_PX, WIDTH_PX), 254, dtype=np.uint8)
    map_img = Image.fromarray(map_arr)
    map_draw = ImageDraw.Draw(map_img)
    wall_th = 4
    map_draw.rectangle([0, 0, WIDTH_PX - 1, wall_th], fill=0)
    map_draw.rectangle([0, HEIGHT_PX - 1 - wall_th, WIDTH_PX - 1, HEIGHT_PX - 1], fill=0)
    map_draw.rectangle([0, 0, wall_th, HEIGHT_PX - 1], fill=0)
    map_draw.rectangle([WIDTH_PX - 1 - wall_th, 0, WIDTH_PX - 1, HEIGHT_PX - 1], fill=0)

    map_png = os.path.join(MAPS_DIR, "six_corner_maze_map.png")
    map_yaml_path = os.path.join(MAPS_DIR, "six_corner_maze_map.yaml")
    map_img.save(map_png)
    save_yaml({
        'image': 'six_corner_maze_map.png', 'mode': 'trinary', 'resolution': RES,
        'origin': ORIGIN, 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25
    }, map_yaml_path)
    print("Saved base map -> " + map_png)

    # --- 2. Keepout mask: true path + wrong-direction dead-end stubs ---
    mask_arr = np.zeros((HEIGHT_PX, WIDTH_PX), dtype=np.uint8)
    mask_img = Image.fromarray(mask_arr)
    mask_draw = ImageDraw.Draw(mask_img)

    true_segments = [
        (START, C1), (C1, C2), (C2, C3), (C3, C4), (C4, C5), (C5, C6), (C6, GOAL),
    ]
    wrong_segments = [
        (C1, C1_WRONG), (C2, C2_WRONG), (C3, C3_WRONG),
        (C4, C4_WRONG), (C5, C5_WRONG), (C6, C6_WRONG),
    ]
    for p1, p2 in true_segments + wrong_segments:
        draw_corridor_segment(mask_draw, p1, p2, CORRIDOR_W, ORIGIN, RES, HEIGHT_PX)

    # No turn pocket step here -- see module docstring. Verified by direct
    # pixel inspection that draw_corridor_segment's own padding already
    # covers every one of the six corners with no notch, and that adding
    # an extra pocket here silently bridged all four rows together.

    # Soft inflation gradient (same 0.55m as every other corridor in this
    # project, for DWB cost consistency -- this only softens the FREE side
    # of the already-drawn hard boundary above, so it cannot bridge two
    # separately-occupied rows no matter how large it is; unlike the hard
    # geometry above, this one constant doesn't need re-deriving per maze).
    final_mask_arr = np.array(mask_img)
    final_mask_arr = bake_inflation_gradient(final_mask_arr, RES, gradient_width_m=0.55)
    mask_img = Image.fromarray(final_mask_arr)

    mask_png = os.path.join(MASKS_DIR, "six_corner_keepout_mask.png")
    mask_yaml_path = os.path.join(MASKS_DIR, "six_corner_keepout_mask.yaml")
    mask_img.save(mask_png)
    save_yaml({
        'image': 'six_corner_keepout_mask.png', 'mode': 'scale', 'resolution': RES,
        'origin': ORIGIN, 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25
    }, mask_yaml_path)
    print("Saved keepout mask (with soft inflation gradient) -> " + mask_png)

    # --- 3. Waypoints: true path + wrong-direction dead ends ---
    # yaw = heading of travel INTO each node (so arrival orientation makes
    # physical sense -- the wrong nodes end up literally facing the dead
    # end / wall, matching how this was described when specifying the
    # maze: driving the wrong way "ends up facing the wall").
    def pose(xy, yaw):
        return {'x': xy[0], 'y': xy[1], 'z': 0.0, 'yaw': yaw}

    import math
    waypoints = {
        'START': pose(START, 0.0),
        'C1': pose(C1, 0.0),
        'C2': pose(C2, math.pi / 2),
        'C3': pose(C3, math.pi),
        'C4': pose(C4, math.pi / 2),
        'C5': pose(C5, 0.0),
        'C6': pose(C6, math.pi / 2),
        'GOAL': pose(GOAL, math.pi),
        'C1_WRONG': pose(C1_WRONG, -math.pi / 2),
        'C2_WRONG': pose(C2_WRONG, 0.0),
        'C3_WRONG': pose(C3_WRONG, -math.pi / 2),
        'C4_WRONG': pose(C4_WRONG, math.pi),
        'C5_WRONG': pose(C5_WRONG, -math.pi / 2),
        'C6_WRONG': pose(C6_WRONG, 0.0),
    }
    # Correct-direction label per corner, for the future coordinator logic
    # (which direction is "right" at each of the six decision points).
    turn_directions = {'C1': 'LEFT', 'C2': 'LEFT', 'C3': 'RIGHT',
                        'C4': 'RIGHT', 'C5': 'LEFT', 'C6': 'LEFT'}

    # Explicit corner order for the coordinator to walk through -- not left
    # to be inferred from dict key order (save_yaml/yaml.dump sorts keys
    # alphabetically, which happens to match C1..C6 numeric order today,
    # but that's incidental, not something the coordinator should rely on).
    corner_sequence = ['C1', 'C2', 'C3', 'C4', 'C5', 'C6']

    wp_path = os.path.join(WP_DIR, "six_corner_waypoints.yaml")
    save_yaml({'waypoints': waypoints, 'turn_directions': turn_directions,
               'corner_sequence': corner_sequence}, wp_path)
    print("Saved waypoints -> " + wp_path)

    print(f"\nRoom: {SIZE_X_M}m x {SIZE_Y_M}m, corridor {CORRIDOR_W}m, no turn pocket "
          f"(see docstring)")
    print(f"Wrong-direction stub lengths: C1/C2/C4/C6={FULL_STUB}m, C3/C5={SHORT_STUB}m (room-constrained)")


if __name__ == "__main__":
    main()
