#!/usr/bin/env python3
"""
Generates a Gazebo world (shifted), static map, and waypoints file for the
wall-course six-corner diagnostic environment, from the wall geometry in
the user-supplied
container_setup/gazebo_worlds/tiago_wall_course_sixcorner.world.

PURPOSE (see docs/protocols/phase_test_protocols.md, "Wall-Course diagnostic
environment"): this is deliberately NOT a replacement for the project's
real end-goal maze (six_corner_maze_map, a purely virtual/mask-enforced
corridor -- the whole point of this project is validating that a virtual
boundary alone, with no physical wall, can safely constrain a
BCI-controlled robot). Real walls here would make any keepout-safety
result meaningless (the walls, not the mask, would be preventing
excursions). This exists ONLY to let the coordinator's own software
(multi-decision state machine, per-corner logging) be tested in a
reliable environment, decoupling "is the code right" from "is AMCL
confused" -- both questions this project has repeatedly conflated when
localization was the only thing failing. No keepout mask is generated or
used here at all; that layer isn't part of what this environment tests.

WHY THIS SCRIPT SHIFTS THE COORDINATES (2026-09-15 finding): the
user-supplied .world file uses the room's own SW corner as (0,0), with
START at (1.7653, 1.7653). But TIAGo's Gazebo spawn point is fixed at
world (0,0) -- confirmed live, `tiago_128_gazebo.launch.py` exposes no
spawn-pose argument at all -- so loading that file as-is spawns the robot
sitting exactly in the corner where the south and west outer walls meet,
wedged against both. A live test confirmed this: navigating away from
that spawn point aborted after 16 recoveries, a genuine physical stuck-
at-spawn problem, not a maze reliability issue. Every other custom world
in this project (large_maze_map, six_corner_maze_map) was deliberately
designed the other way around -- START placed AT world (0,0) -- for
exactly this reason. This script applies that same shift here: every
wall pose, the map origin, and every waypoint are translated by
(-1.7653, -1.7653) so START lands on the robot's actual fixed spawn
point. The ORIGINAL user-supplied .world file is left untouched as the
reference copy; this script writes a separate, shifted copy alongside it.

Wall coordinates in WALLS below are transcribed directly from the
original .world file's own <pose>/<size> values (not re-derived), so the
shifted output stays a faithful (just translated) picture of what the
user actually supplied.
"""
import os
import numpy as np
from PIL import Image, ImageDraw
import math

RES = 0.05
SIZE_X_M = 6.35
SIZE_Y_M = 8.89

MAPS_DIR = "/home/user/exchange/tiago_ws/src/config/maps"
WP_DIR = "/home/user/exchange/tiago_ws/src/config/waypoints"
WORLDS_DIR = "/home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/gazebo_worlds"

# START's position in the ORIGINAL (unshifted) file -- also the shift
# amount applied to everything below, so START lands at (0,0).
SHIFT_X, SHIFT_Y = 1.7653, 1.7653

# (center_x, center_y, length, thickness, yaw) for every wall, transcribed
# from the ORIGINAL tiago_wall_course_sixcorner.world's own <pose>/<size>
# entries (pre-shift; the shift is applied uniformly in main()).
WALLS_ORIGINAL = [
    (3.175, 0.0,     6.40,   0.05, 0.0,        "Wall1 outer south"),
    (3.175, 8.89,    6.40,   0.05, 0.0,        "Wall2 outer north"),
    (0.0,   4.445,   8.94,   0.05, math.pi/2,  "Wall3 outer west"),
    (6.35,  4.445,   8.94,   0.05, math.pi/2,  "Wall4 outer east"),
    (3.175, 0.9783,  4.4434, 0.05, 0.0,        "Wall5"),
    (5.3717, 2.65853, 3.41047, 0.05, math.pi/2, "Wall6"),
    (3.962, 4.33877, 2.8694, 0.05, 0.0,        "Wall7"),
    (2.5523, 4.445,  0.26247, 0.05, math.pi/2, "Wall8 (C3 notch)"),
    (3.962, 4.55123, 2.8694, 0.05, 0.0,        "Wall9"),
    (5.3717, 6.23147, 3.41047, 0.05, math.pi/2, "Wall10"),
    (3.175, 7.9117,  4.4434, 0.05, 0.0,        "Wall11"),
    (0.9783, 7.1247, 1.624,  0.05, math.pi/2,  "Wall12 (GOAL end cap)"),
    (2.388, 6.3377,  2.8694, 0.05, 0.0,        "Wall13"),
    (3.7977, 6.23147, 0.26247, 0.05, math.pi/2, "Wall14 (C4 notch)"),
    (2.388, 6.12523, 2.8694, 0.05, 0.0,        "Wall15"),
    (0.9783, 4.445,  3.41047, 0.05, math.pi/2, "Wall16"),
    (2.388, 2.76477, 2.8694, 0.05, 0.0,        "Wall17"),
    (3.7977, 2.65853, 0.26247, 0.05, math.pi/2, "Wall18 (C1 notch)"),
    (2.388, 2.5523,  2.8694, 0.05, 0.0,        "Wall19"),
    (0.9783, 1.7653, 1.624,  0.05, math.pi/2,  "Wall20 (START end cap)"),
]

# Waypoints (pre-shift, i.e. in the ORIGINAL file's own frame) -- same
# row/column grid and L-L-R-R-L-L sequence as six_corner_waypoints.yaml.
# Row/column centerlines derived from the paired wall positions above
# (e.g. row1 centerline = midpoint of Wall5 and Wall19's y-poses); values
# match the START/GOAL markers baked into the original file exactly.
X_LEFT, X_RIGHT = 1.7653, 4.5847
Y1, Y2, Y3, Y4 = 1.7653, 3.55177, 5.33823, 7.1247


def world_to_pixel(x, y, origin, resolution, height):
    ox, oy = origin[0], origin[1]
    col = int((x - ox) / resolution)
    row = int(height - 1 - ((y - oy) / resolution))
    return col, row


def draw_wall(draw, cx, cy, length, thickness, yaw, origin, res, height):
    half_l, half_t = length / 2.0, thickness / 2.0
    if abs(yaw) < 1e-6:
        x0, x1 = cx - half_l, cx + half_l
        y0, y1 = cy - half_t, cy + half_t
    else:
        x0, x1 = cx - half_t, cx + half_t
        y0, y1 = cy - half_l, cy + half_l
    c0, r0 = world_to_pixel(x0, y0, origin, res, height)
    c1, r1 = world_to_pixel(x1, y1, origin, res, height)
    draw.rectangle([min(c0, c1), min(r0, r1), max(c0, c1), max(r0, r1)], fill=0)


def save_yaml(data, out_path):
    import yaml
    with open(out_path, 'w') as f:
        yaml.dump(data, f, default_flow_style=False)


def wall_sdf(name, cx, cy, length, thickness, yaw):
    if abs(yaw) < 1e-6:
        sx, sy = length, thickness
    else:
        sx, sy = thickness, length
    return f"""
    <model name="{name}">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx} {sy} 2.0</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx} {sy} 2.0</size></box></geometry>
          <material><ambient>0.7 0.7 0.7 1</ambient><diffuse>0.7 0.7 0.7 1</diffuse></material>
        </visual>
      </link>
      <pose>{cx:.4f} {cy:.4f} 1.0 0 0 {yaw:.6f}</pose>
    </model>"""


def main():
    os.makedirs(MAPS_DIR, exist_ok=True)
    os.makedirs(WP_DIR, exist_ok=True)

    walls_shifted = [
        (cx - SHIFT_X, cy - SHIFT_Y, length, thickness, yaw, name)
        for cx, cy, length, thickness, yaw, name in WALLS_ORIGINAL
    ]

    origin_x = 0.0 - SHIFT_X
    origin_y = 0.0 - SHIFT_Y
    ORIGIN = [origin_x, origin_y, 0.0]
    WIDTH_PX = int(round(SIZE_X_M / RES))
    HEIGHT_PX = int(round(SIZE_Y_M / RES))

    # --- 1. Shifted Gazebo world (original file left untouched) ---
    models_sdf = "".join(
        wall_sdf(name.split()[0], cx, cy, length, thickness, yaw)
        for cx, cy, length, thickness, yaw, name in walls_shifted
    )
    world_sdf = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="closed_loop_world">
    <!--
      Wall-course six-corner maze, SHIFTED so START lands at world (0,0)
      -- TIAGo's Gazebo spawn point (no launch-time override exists) --
      instead of the room's SW corner as in the original user-supplied
      file. See generate_wall_course_map.py's module docstring for why.
      Original, unshifted reference: tiago_wall_course_sixcorner.world.
    -->
    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
{models_sdf}

    <model name="StartMarker">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>0.3</radius><length>0.02</length></cylinder></geometry>
          <material><ambient>0 0.6 0.3 1</ambient><diffuse>0 0.8 0.4 1</diffuse></material>
        </visual>
      </link>
      <pose>0 0 0.01 0 0 0</pose>
    </model>
    <model name="GoalMarker">
      <static>true</static>
      <link name="link">
        <visual name="visual">
          <geometry><cylinder><radius>0.3</radius><length>0.02</length></cylinder></geometry>
          <material><ambient>0.4 0.1 0.5 1</ambient><diffuse>0.55 0.15 0.65 1</diffuse></material>
        </visual>
      </link>
      <pose>{X_LEFT - SHIFT_X:.4f} {Y4 - SHIFT_Y:.4f} 0.01 0 0 0</pose>
    </model>
  </world>
</sdf>
"""
    world_path = os.path.join(WORLDS_DIR, "tiago_wall_course_sixcorner_shifted.world")
    with open(world_path, "w") as f:
        f.write(world_sdf)
    print(f"Saved shifted Gazebo world -> {world_path}")

    # --- 2. Static map (real walls drawn in), same shifted frame ---
    arr = np.full((HEIGHT_PX, WIDTH_PX), 254, dtype=np.uint8)
    img = Image.fromarray(arr)
    draw = ImageDraw.Draw(img)
    for cx, cy, length, thickness, yaw, _name in walls_shifted:
        draw_wall(draw, cx, cy, length, thickness, yaw, ORIGIN, RES, HEIGHT_PX)

    map_png = os.path.join(MAPS_DIR, "wall_course_sixcorner_map.png")
    map_yaml = os.path.join(MAPS_DIR, "wall_course_sixcorner_map.yaml")
    img.save(map_png)
    save_yaml({
        'image': 'wall_course_sixcorner_map.png', 'mode': 'trinary', 'resolution': RES,
        'origin': ORIGIN, 'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.25
    }, map_yaml)
    print(f"Saved base map (real walls drawn in, shifted frame) -> {map_png}")

    # --- 3. Waypoints, same shifted frame ---
    def pose(x, y, yaw):
        return {'x': x - SHIFT_X, 'y': y - SHIFT_Y, 'z': 0.0, 'yaw': yaw}

    waypoints = {
        'START': pose(X_LEFT, Y1, 0.0),
        'C1': pose(X_RIGHT, Y1, math.pi / 2),
        'C2': pose(X_RIGHT, Y2, math.pi),
        'C3': pose(X_LEFT, Y2, math.pi / 2),
        'C4': pose(X_LEFT, Y3, 0.0),
        'C5': pose(X_RIGHT, Y3, math.pi / 2),
        'C6': pose(X_RIGHT, Y4, math.pi),
        'GOAL': pose(X_LEFT, Y4, math.pi),
    }
    turn_directions = {'C1': 'LEFT', 'C2': 'LEFT', 'C3': 'RIGHT',
                        'C4': 'RIGHT', 'C5': 'LEFT', 'C6': 'LEFT'}
    corner_sequence = ['C1', 'C2', 'C3', 'C4', 'C5', 'C6']

    # No <corner>_WRONG waypoints: the real walls form a single Hamiltonian
    # path with no side-branches at all, so there is no physical space for
    # a wrong-direction dead end here -- this environment cannot be used
    # to test the retry-on-wrong-turn behavior (that's tested on the real
    # virtual maze instead, at an early corner where localization has
    # been reliably healthy in every test run so far).
    wp_path = os.path.join(WP_DIR, "wall_course_sixcorner_waypoints.yaml")
    save_yaml({'waypoints': waypoints, 'turn_directions': turn_directions,
               'corner_sequence': corner_sequence}, wp_path)
    print(f"Saved waypoints (correct-path only, no wrong-turn stubs) -> {wp_path}")


if __name__ == "__main__":
    main()
