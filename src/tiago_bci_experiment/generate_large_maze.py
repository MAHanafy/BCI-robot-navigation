#!/usr/bin/env python3
"""
Generates a larger, 4-turn branching maze:
  START -> P1 (turn 1, decision point) -> branch-specific turns 2,3,4 -> GOAL_LEFT/GOAL_RIGHT
Reuses mask_generator.py helpers (world_to_map_pixel, draw_corridor_segment, save_yaml).
"""
import os, sys
import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, "/home/user/exchange/tiago_ws/src/tiago_bci_experiment")
from mask_generator import world_to_map_pixel, draw_corridor_segment, save_yaml, bake_inflation_gradient

RES = 0.05
# Widened from the original 1.8m (2026-09-02): the reliability sweep
# confirmed a robot with a 0.275m footprint radius can end up with as
# little as 0.14m clearance to the corridor's own straight-segment edge
# when its path deviates from centerline -- and real deviations up to
# 0.76-0.85m from centerline were directly observed (NavfnPlanner cutting
# corners under its cost-weighted search, even with the mask's inflation
# gradient in place). 2.6m half-width (1.3m) leaves >=0.275m clearance
# even at an ~0.85-1.0m deviation, which the earlier 1.8m width (0.9m
# half-width) structurally could not. See the large-maze navigation-
# timeout section in docs/protocols/phase_test_protocols.md for the full
# investigation this number comes from.
CORRIDOR_W = 2.6
ORIGIN = [-3.0, -15.0, 0.0]
SIZE_X_M = 24.0
SIZE_Y_M = 30.0
WIDTH_PX = int(SIZE_X_M / RES)   # 480
HEIGHT_PX = int(SIZE_Y_M / RES)  # 600

MAPS_DIR = "/home/user/exchange/tiago_ws/src/config/maps"
MASKS_DIR = "/home/user/exchange/tiago_ws/src/config/keepout_masks"
WP_DIR = "/home/user/exchange/tiago_ws/src/config/waypoints"

# Waypoints (also the corridor corners - decision point + branch turns)
START = (0.0, 0.0)
P1 = (6.0, 0.0)          # turn 1 (decision point)
R2 = (6.0, -6.0)         # turn 2 (right branch)
R3 = (12.0, -6.0)        # turn 3 (right branch)
R4 = (12.0, -12.0)       # turn 4 (right branch)
GOAL_RIGHT = (18.0, -12.0)
L2 = (6.0, 6.0)          # turn 2 (left branch)
L3 = (12.0, 6.0)         # turn 3 (left branch)
L4 = (12.0, 12.0)        # turn 4 (left branch)
GOAL_LEFT = (18.0, 12.0)


def main():
    os.makedirs(MAPS_DIR, exist_ok=True)
    os.makedirs(MASKS_DIR, exist_ok=True)
    os.makedirs(WP_DIR, exist_ok=True)

    # --- 1. Base map: open room with border walls only ---
    map_arr = np.full((HEIGHT_PX, WIDTH_PX), 254, dtype=np.uint8)
    map_img = Image.fromarray(map_arr)
    map_draw = ImageDraw.Draw(map_img)
    wall_th = 4  # thin walls, matches maze_map proportions
    map_draw.rectangle([0, 0, WIDTH_PX - 1, wall_th], fill=0)
    map_draw.rectangle([0, HEIGHT_PX - 1 - wall_th, WIDTH_PX - 1, HEIGHT_PX - 1], fill=0)
    map_draw.rectangle([0, 0, wall_th, HEIGHT_PX - 1], fill=0)
    map_draw.rectangle([WIDTH_PX - 1 - wall_th, 0, WIDTH_PX - 1, HEIGHT_PX - 1], fill=0)

    map_png = os.path.join(MAPS_DIR, "large_maze_map.png")
    map_yaml_path = os.path.join(MAPS_DIR, "large_maze_map.yaml")
    map_img.save(map_png)
    save_yaml({
        'image': 'large_maze_map.png', 'mode': 'trinary', 'resolution': RES,
        'origin': ORIGIN, 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25
    }, map_yaml_path)
    print("Saved base map -> " + map_png)

    # --- 2. Keepout mask: 4-turn branching corridor ---
    mask_arr = np.zeros((HEIGHT_PX, WIDTH_PX), dtype=np.uint8)
    mask_img = Image.fromarray(mask_arr)
    mask_draw = ImageDraw.Draw(mask_img)

    segments = [
        (START, P1),
        (P1, R2), (R2, R3), (R3, R4), (R4, GOAL_RIGHT),
        (P1, L2), (L2, L3), (L3, L4), (L4, GOAL_LEFT),
    ]
    for p1, p2 in segments:
        draw_corridor_segment(mask_draw, p1, p2, CORRIDOR_W, ORIGIN, RES, HEIGHT_PX)

    # --- 2b. Turn pockets at every interior (two-segment) vertex ---
    # draw_corridor_segment's rectangle is an AXIS-ALIGNED bounding box of the
    # padded segment -- for two segments meeting at a right angle, this still
    # leaves an uncovered notch on the inside of the turn (the padded box of
    # each segment only bulges past its own endpoint along ITS OWN axis, not
    # off-axis). Since KeepoutFilter applies zero inflation cushion at the
    # mask boundary (confirmed Phase 7 finding), a robot whose local plan
    # clips that notch while rounding the corner hits a hard, gradient-free
    # lethal edge with no warning -- confirmed root cause of the large-maze
    # navigation-timeout "No valid trajectories" / "Collision Ahead" wedging
    # at L2 (see docs/protocols/phase_test_protocols.md, large maze section).
    # Fix: explicitly fill a generous square pocket at every vertex shared by
    # two segments so the notch can never appear, regardless of turn angle.
    # TURN_MARGIN must clear the robot's actual footprint radius (confirmed
    # 0.275m live via `ros2 param get .../local_costmap robot_radius`) PLUS
    # normal path-tracking/localization jitter, not just an arbitrary
    # "swing room" guess. History (each value proven too tight, in order):
    #  - 0.3: wedged at L2, AMCL center 0.06-0.16m from the pocket edge.
    #  - 0.7: wedged at L4 on the return (reverse-direction) leg -- AMCL
    #    center only 0.069m inside the pocket edge, and it was a genuine
    #    permanent deadlock (position + covariance identical across two
    #    consecutive trial attempts, footprint pinned against a lethal
    #    cell, could not spin/back up/advance at all). Reverse-direction
    #    turn entry approaches from a different angle than the forward
    #    leg every earlier single-trial test happened to use, so this
    #    edge case wasn't exercised until a multi-trial reliability batch
    #    alternated directions across consecutive trials.
    TURN_MARGIN = 1.0
    turn_vertices = [P1, R2, R3, R4, L2, L3, L4]
    half_pocket = CORRIDOR_W / 2.0 + TURN_MARGIN
    for vx, vy in turn_vertices:
        c1, r1 = world_to_map_pixel(vx - half_pocket, vy - half_pocket, ORIGIN, RES, HEIGHT_PX)
        c2, r2 = world_to_map_pixel(vx + half_pocket, vy + half_pocket, ORIGIN, RES, HEIGHT_PX)
        mask_draw.rectangle([min(c1, c2), min(r1, r2), max(c1, c2), max(r1, r2)], fill=254)

    # --- 2c. Bake a soft inflation gradient into the mask ---
    # The hard binary geometry above (corridor + turn pockets) still defines
    # the true keepout boundary; this only ramps cost smoothly as the free
    # side approaches it, so KeepoutFilter behaves like every other obstacle
    # source in this stack instead of a gradient-free hard wall. See
    # bake_inflation_gradient()'s docstring in mask_generator.py and the
    # 2026-09-02 reliability-sweep root-cause writeup in
    # docs/protocols/phase_test_protocols.md for the full story.
    final_mask_arr = np.array(mask_img)
    final_mask_arr = bake_inflation_gradient(final_mask_arr, RES, gradient_width_m=0.55)
    mask_img = Image.fromarray(final_mask_arr)

    mask_png = os.path.join(MASKS_DIR, "large_maze_keepout_mask.png")
    mask_yaml_path = os.path.join(MASKS_DIR, "large_maze_keepout_mask.yaml")
    mask_img.save(mask_png)
    save_yaml({
        # mode MUST stay 'scale' (not 'trinary') -- trinary thresholds the
        # image back to binary via free_thresh/occupied_thresh, which would
        # destroy the baked gradient entirely.
        'image': 'large_maze_keepout_mask.png', 'mode': 'scale', 'resolution': RES,
        'origin': ORIGIN, 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25
    }, mask_yaml_path)
    print("Saved keepout mask (with soft inflation gradient) -> " + mask_png)

    # --- 3. Waypoints ---
    def pose(xy, yaw):
        return {'x': xy[0], 'y': xy[1], 'z': 0.0, 'yaw': yaw}

    waypoints = {
        'START': pose(START, 0.0),
        'P1': pose(P1, 0.0),
        'GOAL_LEFT': pose(GOAL_LEFT, 1.5708),
        'GOAL_RIGHT': pose(GOAL_RIGHT, -1.5708),
    }
    wp_path = os.path.join(WP_DIR, "large_maze_waypoints.yaml")
    save_yaml({'waypoints': waypoints}, wp_path)
    print("Saved waypoints -> " + wp_path)


if __name__ == "__main__":
    main()
