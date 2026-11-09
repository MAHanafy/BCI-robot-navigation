#!/usr/bin/env python3
"""
Generates large_maze_map.world with:
- 4 border walls (matching large_maze_map.png)
- Landmark pillars spaced along each corridor segment, offset just
  outside the keepout corridor edge on both sides, so AMCL always has
  something real (laser-visible) nearby to localize against -- the
  keepout mask itself is invisible to the laser.
"""
import math

CORRIDOR_W = 2.6  # must stay in sync with generate_large_maze.py's CORRIDOR_W --
                  # widened 2026-09-02; see that file's comment for why. If
                  # this drifts out of sync, pillars get placed inside the
                  # (wider) drivable corridor instead of outside it.
HALF_W = CORRIDOR_W / 2.0
PILLAR_HALF = 0.15
INFLATION_RADIUS = 0.55  # matches costmap inflation_layer.inflation_radius
# Keep the pillar's inflated cost zone entirely outside the drivable corridor:
# offset - pillar_half - inflation_radius >= HALF_W
OFFSET = HALF_W + PILLAR_HALF + INFLATION_RADIUS + 0.1  # +0.1m margin
SPACING = 3.0           # meters between pillars along a segment. Now that
                         # pillars are baked into the base map (AMCL's
                         # likelihood field correctly explains them), dense
                         # spacing is no longer needed for localization --
                         # and dense spacing was making adjacent pillars'
                         # 0.55m inflation zones nearly merge into a
                         # continuous costly wall, boxing DWB in during turns.
PILLAR_SIZE = (0.3, 0.3, 1.5)  # x,y,z

START = (0.0, 0.0)
P1 = (6.0, 0.0)
R2 = (6.0, -6.0)
R3 = (12.0, -6.0)
R4 = (12.0, -12.0)
GOAL_RIGHT = (18.0, -12.0)
L2 = (6.0, 6.0)
L3 = (12.0, 6.0)
L4 = (12.0, 12.0)
GOAL_LEFT = (18.0, 12.0)

SEGMENTS = [
    (START, P1), (P1, R2), (R2, R3), (R3, R4), (R4, GOAL_RIGHT),
    (P1, L2), (L2, L3), (L3, L4), (L4, GOAL_LEFT),
]


def pillars_for_segment(p1, p2):
    x1, y1 = p1
    x2, y2 = p2
    length = math.hypot(x2 - x1, y2 - y1)
    if length < 1e-6:
        return []
    dx, dy = (x2 - x1) / length, (y2 - y1) / length
    # perpendicular unit vector
    px, py = -dy, dx
    n = max(1, math.ceil(length / SPACING))
    pillars = []
    for i in range(1, n):
        t = i * (length / n)
        cx, cy = x1 + dx * t, y1 + dy * t
        for side in (1, -1):
            ox = cx + px * OFFSET * side
            oy = cy + py * OFFSET * side
            pillars.append((ox, oy))
    return pillars


def main():
    all_pillars = []
    for p1, p2 in SEGMENTS:
        all_pillars.extend(pillars_for_segment(p1, p2))

    # de-duplicate near-identical pillars (segments sharing an endpoint
    # can produce pillars close to each other near corners)
    deduped = []
    for x, y in all_pillars:
        if not any(math.hypot(x - ex, y - ey) < 1.0 for ex, ey in deduped):
            deduped.append((x, y))

    models = []
    for i, (x, y) in enumerate(deduped):
        sx, sy, sz = PILLAR_SIZE
        models.append(f"""
    <model name="landmark_pillar_{i}">
      <static>true</static>
      <pose>{x:.2f} {y:.2f} {sz/2:.2f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></visual>
      </link>
    </model>""")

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

    <model name="large_maze_wall_north">
      <static>true</static>
      <pose>9 14.85 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>24.0 0.2 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>24.0 0.2 1.5</size></box></geometry></visual>
      </link>
    </model>
    <model name="large_maze_wall_south">
      <static>true</static>
      <pose>9 -14.85 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>24.0 0.2 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>24.0 0.2 1.5</size></box></geometry></visual>
      </link>
    </model>
    <model name="large_maze_wall_east">
      <static>true</static>
      <pose>20.85 0 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>0.2 30.0 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>0.2 30.0 1.5</size></box></geometry></visual>
      </link>
    </model>
    <model name="large_maze_wall_west">
      <static>true</static>
      <pose>-2.85 0 0.75 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>0.2 30.0 1.5</size></box></geometry></collision>
        <visual name="visual"><geometry><box><size>0.2 30.0 1.5</size></box></geometry></visual>
      </link>
    </model>
{''.join(models)}
  </world>
</sdf>
"""
    out_path = "/tmp/large_maze_map_landmarks.world"
    with open(out_path, "w") as f:
        f.write(world)
    print(f"Wrote {out_path} with {len(deduped)} landmark pillars")


if __name__ == "__main__":
    main()
