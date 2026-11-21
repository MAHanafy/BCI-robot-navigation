#!/usr/bin/env python3
"""
Adds landmark pillars to six_corner_maze.world, for the same reason
large_maze_map needed them: the virtual keepout corridor is invisible to
the laser, and a live test of the six-corner maze (2026-09-11) confirmed
AMCL diverges to the same "total localization loss" range large_maze_map
originally hit (covariance 19.09, vs. the historical 18-23 threshold) --
21 Nav2 recoveries and a live-fire abort at C5, in a real coordinator test
run (see docs/protocols/phase_test_protocols.md for the full trace).

Unlike large_maze_map's pillars (offset sideways from a wide, single-width
corridor into open space), this maze's pillars CANNOT use the standard
"offset perpendicular from the corridor edge" placement large_maze_map
used. That approach needs corridor_half_width + inflation_radius (0.55m)
+ pillar_half + a real buffer of clearance beyond the corridor edge before
hitting anything else -- roughly 1.4m+ here. This maze's internal
row-to-row / column-to-column gaps are only ~0.268m (see
generate_six_corner_maze.py's module docstring for that arithmetic) --
nowhere near enough, regardless of how small the pillar itself is, because
the INFLATION RADIUS (not the pillar's physical size) is what needs the
room, and 0.55m > 0.268m no matter what.

The fix used here: every one of the maze's 7 true-path segments has ONE
end (or one perpendicular side, for the two vertical-adjacent segments)
that opens onto the room's genuine 1.0m OUTER perimeter margin, not an
internal gap -- confirmed by construction, since PERIMETER_CLEARANCE=1.0m
was exactly how far every column/row edge sits from the room's own outer
wall. One pillar is placed per segment, in whichever margin strip that
segment can actually reach, with real (0.1m, ~2px) clearance verified by
hand between the pillar's INFLATED zone and the drivable corridor. No
pillars near the two short wrong-direction dead-end stubs (C3_WRONG,
C5_WRONG) -- they have effectively zero spare room (0.1m stub length)
for anything extra, and are short enough that localization there matters
less than on the main traversed path.
"""
import math

CORRIDOR_W = 1.524  # must stay in sync with generate_six_corner_maze.py
HALF_W = CORRIDOR_W / 2.0
INFLATION_RADIUS = 0.55  # matches costmap inflation_layer.inflation_radius (sitewide)
PILLAR_HALF = 0.1
REAL_BUFFER = 0.1  # ~2px at 0.05m/px -- deliberately larger than the
                   # 0.068m buffer that got silently erased by pixel
                   # rounding earlier in this maze's own mask generation;
                   # this is a soft-cost (inflation) concern, not a hard
                   # boundary, but kept conservative anyway.
OFFSET = HALF_W + REAL_BUFFER + INFLATION_RADIUS + PILLAR_HALF  # 1.512m
PILLAR_SIZE = (0.2, 0.2, 1.5)

# Node layout -- copied from generate_six_corner_maze.py (kept in sync
# manually since this file doesn't import that one, to stay a standalone
# "world description" script matching generate_large_maze_world.py's
# existing pattern in this project).
DX = 2.825999999999999
DY1 = 1.7919999999999998
DY2 = 3.584
DY3 = 5.3759999999999994

# Room walls -- must match six_corner_maze.world exactly. Defined here
# (rather than down by main()) since the margin-strip sweep below needs
# them too.
ORIGIN = [-1.762, -1.762, 0.0]
SIZE_X_M = 6.35
SIZE_Y_M = 8.9

# Pillar sets, selectable below -- kept as real, live code (not one
# overwriting the other in history) because the localization investigation
# in docs/protocols/phase_test_protocols.md has been A/B-testing between them:
#   PILLAR_SET = "0"  -- no pillars at all, just the 4 outer walls. The
#     baseline to re-test FIRST now that the actual root cause of every
#     "reliability" result to date was found to be a world-file-loading
#     bug (see phase_test_protocols.md's 2026-09-15 correction) -- every
#     earlier pillar/AMCL comparison below was measured against an empty
#     Gazebo world, not against this maze's real geometry, so none of it
#     is trustworthy evidence that pillars are actually necessary here.
#   PILLAR_SET = "7"  -- one pillar per true-path segment. Looked best of
#     the pillar configurations tried, but that comparison predates the
#     world-loading fix and needs re-establishing, not assuming.
#   PILLAR_SET = "13" -- every margin strip swept densely. Looked worse
#     than the 7-pillar set, same caveat as above.
# Change PILLAR_SET to switch which one this script writes/bakes.
PILLAR_SET = "0"

WALL_CLEAR = 0.25   # keep pillars this far from the room's own outer wall
SPACING = 1.8       # only used by the "13" set's margin-strip sweep


def _sweep(fixed_val, lo, hi, fixed_is_y):
    """Pillar centers every SPACING meters from lo to hi (exclusive-ish),
    at a fixed depth-into-the-margin coordinate. Used by the "13" set."""
    pts = []
    n = max(1, round((hi - lo) / SPACING))
    for i in range(n + 1):
        t = lo + i * (hi - lo) / n
        pts.append((t, fixed_val) if not fixed_is_y else (fixed_val, t))
    return pts


def _pillars_0():
    return []


def _pillars_7():
    return [
        (DX / 2, 0 - OFFSET),                  # START-C1, bottom margin
        (DX / 2, DY3 + OFFSET),                # C6-GOAL, top margin
        (DX + OFFSET, DY1 / 2),                # C1-C2, right margin
        (DX + OFFSET, (DY2 + DY3) / 2),        # C5-C6, right margin
        (0 - OFFSET, (DY1 + DY2) / 2),         # C3-C4, left margin
        (0 - OFFSET, DY1),                     # C2-C3, left margin (row y2's own end)
        (DX + OFFSET, DY2),                    # C4-C5, right margin (row y3's own end)
    ]


def _pillars_13():
    bottom_lo, bottom_hi = ORIGIN[0] + WALL_CLEAR, ORIGIN[0] + SIZE_X_M - WALL_CLEAR
    left_lo, left_hi = ORIGIN[1] + WALL_CLEAR, ORIGIN[1] + SIZE_Y_M - WALL_CLEAR
    all_pillars = (
        [(x, 0 - OFFSET) for x, _ in _sweep(0, bottom_lo, bottom_hi, False)] +           # bottom margin
        [(x, DY3 + OFFSET) for x, _ in _sweep(0, bottom_lo, bottom_hi, False)] +         # top margin
        [(DX + OFFSET, y) for _, y in _sweep(0, left_lo, left_hi, True)] +               # right margin
        [(0 - OFFSET, y) for _, y in _sweep(0, left_lo, left_hi, True)]                  # left margin
    )
    # The bottom/top sweeps' end points and the left/right sweeps' end
    # points can land on nearly the same spot near the room's four
    # corners -- dedup rather than spawn two overlapping pillar models.
    deduped = []
    for x, y in all_pillars:
        if not any(math.hypot(x - ex, y - ey) < 0.5 for ex, ey in deduped):
            deduped.append((x, y))
    return deduped


# The margin strips aren't ONLY empty space -- C2_WRONG/C4_WRONG/C6_WRONG
# (the three full-length 1.5m wrong-direction dead-end stubs) also reach
# into these same strips (that's where their own margin-facing design put
# them too -- see generate_six_corner_maze.py). A pure geometric offset
# from the true-path segments doesn't know about those stubs and can
# place a pillar candidate right inside one of them (confirmed: 3 of the
# "13" set's original candidates did exactly this). Filter every
# candidate against the ACTUAL keepout mask rather than trying to
# hand-derive each stub's exact reach -- reject anything that lands on a
# drivable (free) mask cell, whether that's the main path or a
# wrong-direction stub.
def _filter_against_mask(candidates):
    import os
    import numpy as np
    from PIL import Image
    mask_path = "/home/user/exchange/tiago_ws/src/config/keepout_masks/six_corner_keepout_mask.png"
    if not os.path.exists(mask_path):
        print(f"WARNING: {mask_path} not found -- skipping mask-collision filter "
              f"(run generate_six_corner_maze.py first if this is a fresh checkout)")
        return candidates
    mask = np.array(Image.open(mask_path))
    res = 0.05
    h = mask.shape[0]
    kept = []
    for x, y in candidates:
        col = int((x - ORIGIN[0]) / res)
        row = int(h - 1 - ((y - ORIGIN[1]) / res))
        if 0 <= row < h and 0 <= col < mask.shape[1] and mask[row, col] >= 200:
            print(f"  dropping pillar candidate ({x:.2f},{y:.2f}) -- lands on a drivable mask cell")
            continue
        kept.append((x, y))
    return kept


_PILLAR_FUNCS = {"0": _pillars_0, "7": _pillars_7, "13": _pillars_13}
PILLARS = _filter_against_mask(_PILLAR_FUNCS[PILLAR_SET]())


def main():
    models = []
    for i, (x, y) in enumerate(PILLARS):
        sx, sy, sz = PILLAR_SIZE
        models.append(f"""
    <model name="landmark_pillar_{i}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {sz/2:.2f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual>
      </link>
    </model>""")

    xmin, xmax = ORIGIN[0], ORIGIN[0] + SIZE_X_M
    ymin, ymax = ORIGIN[1], ORIGIN[1] + SIZE_Y_M
    cx, cy = (xmin + xmax) / 2, (ymin + ymax) / 2

    world = f"""<?xml version="1.0" ?>
<sdf version="1.6">
  <world name="default">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
    <physics type="ode">
      <real_time_update_rate>1000.0</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
    </physics>

    <model name="six_corner_wall_south">
      <static>true</static>
      <pose>{cx:.3f} {ymin:.3f} 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{SIZE_X_M} 0.2 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{SIZE_X_M} 0.2 1.5</size></box></geometry></visual>
      </link>
    </model>
    <model name="six_corner_wall_north">
      <static>true</static>
      <pose>{cx:.3f} {ymax:.3f} 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{SIZE_X_M} 0.2 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{SIZE_X_M} 0.2 1.5</size></box></geometry></visual>
      </link>
    </model>
    <model name="six_corner_wall_west">
      <static>true</static>
      <pose>{xmin:.3f} {cy:.3f} 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>0.2 {SIZE_Y_M} 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>0.2 {SIZE_Y_M} 1.5</size></box></geometry></visual>
      </link>
    </model>
    <model name="six_corner_wall_east">
      <static>true</static>
      <pose>{xmax:.3f} {cy:.3f} 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>0.2 {SIZE_Y_M} 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>0.2 {SIZE_Y_M} 1.5</size></box></geometry></visual>
      </link>
    </model>
{''.join(models)}
  </world>
</sdf>
"""
    out_path = "/home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/gazebo_worlds/six_corner_maze.world"
    with open(out_path, "w") as f:
        f.write(world)
    print(f"Wrote {out_path} with {len(PILLARS)} landmark pillars")


if __name__ == "__main__":
    main()
