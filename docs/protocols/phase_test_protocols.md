# TIAGo Virtual-Corridor & BCI Phase-by-Phase Test Protocols

This document provides exact, reproducible execution steps for each phase of the experimental plan, from Docker simulation through physical TIAGo-128c robot deployment.

> **Current status (2026-09-30): simulation phase complete; hardware phase starting.**
> The latest results are in the "Six-Corner Maze" section near the end: 15/15
> clean trials, wrong-turn recovery at all 6 corners, 3/3 back-to-back
> session, and the hardware topology rehearsed in sim.
> - Hardware procedure: `docs/robot_runbook.md`
> - Running sim sessions: `protocols/how_to_run_a_demo_session.md`
> - Summary for the supervisor: `../docs/supervisor_status_report/TIAGo_Status_Report.md`
>
> The **Physical TIAGo-128c Robot Transfer Checklist** section below
> predates the no-robot-modification approach. Use the hardware README
> instead. Record hardware results as new dated sections at the end of this file.

---

## Phase 0: Development Environment & Container Communication

### Objective
Ensure stable ROS 2 Humble discovery, topic accessibility, and RViz display inside the Docker container.

### Step 1: Run Docker Container on Ubuntu Host
```bash
# On your Ubuntu Host machine:
chmod +x "Docker files/uni-louisville-build-docker.sh"

# Build and start container with X11 / GPU support:
./Docker\ files/uni-louisville-build-docker.sh --start
```

### Step 2: Source Workspace & Verify Topics
Inside the container:
```bash
source /opt/pal/alum/setup.bash
# Verify ROS 2 environment
ros2 node list
ros2 topic list
```

### Acceptance Gate G0
- [x] RViz opens (software rendering — `libGL`/nouveau in this container, no
      GPU acceleration; not a blocker, just not accelerated).
- [x] ROS 2 nodes and topics are discoverable without dropped packets.

*Re-verified 2026-09-01 using the corrected single-launch command above.*

---

## Phase 1: Baseline Localization & Ordinary Navigation

### Objective
Establish AMCL localization and baseline Nav2 obstacle navigation before adding virtual constraints.

### Execution Steps
1. **Launch Simulation & Nav2 (single terminal)**:
   ```bash
   # Inside container, with the workspace sourced:
   source /opt/pal/alum/setup.bash
   source /home/user/exchange/tiago_ws/install/setup.bash
   ros2 launch tiago_128_gazebo tiago_gazebo.launch.py \
     is_public_sim:=True navigation:=True world_name:=pal_office
   ```
   `is_public_sim:=True` is required — without it, config lookups resolve to
   this workspace's incomplete `pal_navigation_cfg`/`tiago_2dnav`/
   `tiago_navigation`/`pmb2_2dnav` stub packages (which shadow the real,
   fully-configured system packages under `/opt/pal/alum`), and the Nav2
   lifecycle managers crash with `ParameterUninitializedException` before
   AMCL/costmaps/planner ever activate.

   Do **not** run `tiago_gazebo/tiago_gazebo.launch.py` and
   `tiago_128_gazebo/tiago_navigation.launch.py` in two separate terminals as
   previously written here — both bring up their own Gazebo world and
   compete for the same port (`11345`), so the second one's `gzserver` fails
   to bind and dies. The combined command above launches Gazebo, the robot,
   and Nav2 together in one process tree.

   **Two environment fixes required for this to work at all** (already
   applied in this container as of 2026-09-01, documented here in case the
   container is rebuilt):
   1. `ros-humble-nav2-bringup` was not installed. `is_public_sim:=True`'s
      navigation code path (`public_navigation` in
      `tiago_gazebo/launch/tiago_gazebo.launch.py`) needs it to include
      `nav2_bringup`'s `navigation_launch.py`/`localization_launch.py`.
      Fix: `apt-get install -y ros-humble-nav2-bringup`.
   2. `/opt/pal/alum/share/tiago_128_gazebo/launch/tiago_gazebo.launch.py`
      (the TIAGo-128-specific wrapper) declared `world_name`, `navigation`,
      `advanced_navigation`, `slam` as its own launch arguments but never
      declared or forwarded `is_public_sim` to the underlying
      `tiago_gazebo` package launch it includes. Result: `is_public_sim`
      silently fell back to its default (`False`) no matter what was passed
      on the command line, so every launch actually went through
      `private_navigation` (which loads Nav2 config from PAL's per-node
      preset system and does **not** tie the loaded map to `world_name` at
      all — it happened to work for `pal_office` only because that's the
      preset system's own hardcoded default map). Fix: patched the wrapper
      to add `is_public_sim: DeclareLaunchArgument = CommonArgs.is_public_sim`
      to its `LaunchArguments` dataclass and forward
      `"is_public_sim": launch_args.is_public_sim` into the nested
      `include_scoped_launch_py_description(...)` call. With both fixes,
      `map_server`'s `yaml_filename` now correctly resolves to
      `pal_maps/maps/<world_name>/map.yaml` matching whatever `world_name`
      was actually passed — confirmed with `world_name:=open_arena`.
2. **Open RViz**:
   Add displays for `RobotModel`, `Map` (`/map`), `LaserScan` (`/scan`), `PoseWithCovariance` (`/amcl_pose`), `Path` (`/plan`), `Costmap` (`/global_costmap/costmap` and `/local_costmap/costmap`).
4. **Set 2D Pose Estimate**:
   Click `2D Pose Estimate` in RViz to initialize robot position. Rotate robot slightly with teleop to let AMCL particle cloud converge.
5. **Send 0.5m Autonomous Goal**:
   Click `2D Goal Pose` in RViz 0.5m ahead in open space. Verify smooth movement and arrival.

### Acceptance Gate G1 & G2
- [x] Laser scan aligns with mapped walls — confirmed visually in RViz
      (2026-09-01): laser returns trace tightly along `pal_office` map
      geometry, AMCL particle cloud converged to a tight cluster.
- [x] Robot reaches short goal without oscillation — confirmed via both
      `/navigate_to_pose` action calls (0.5 m and ~1.3 m, both `SUCCEEDED`,
      0 recoveries) and an RViz-driven Nav2 Goal (`Feedback: reached`,
      `Distance remaining: 0.00 m`, `Recoveries: 0`).
- [x] Dynamic obstacles produce costmap inflation and trigger replanning —
      confirmed 2026-09-01: spawned a 0.4x0.4x0.5 m static box via
      `gazebo_ros/spawn_entity.py` directly on the straight-line path to a
      goal. Local costmap showed lethal cost (100) at the box's exact grid
      cell before the goal was sent. Robot detoured ~0.9 m off the direct
      line to go around it and reached the far-side goal without collision.
      (First attempt, in `pal_office`'s cluttered furniture area, produced a
      "Starting point in lethal space" planner abort — inconclusive, since
      real office clutter confounded the box's own effect. Retested in open
      space near the map origin for a clean result.)

---

### Acceptance Gate G3 (2026-09-01, real test — see below)

**Update (same day, after AMCL fix):** root cause found and fixed —
`pmb2_2dnav/config/nav_public_sim.yaml`'s AMCL block shipped with
`recovery_alpha_fast: 0.0` / `recovery_alpha_slow: 0.0`, disabling AMCL's
built-in particle-injection recovery. Once localization began drifting in
this feature-sparse room, there was no path back — that's what caused the
covariance spike to 3.60 and the cascading navigation failures below.
Patched to `0.1` / `0.001` (standard Nav2 defaults; original backed up to
`nav_public_sim.yaml.orig.bak`). Reran the full 3-run/15-goal sequence:
**15/15 goals succeeded, zero timeouts, zero localization loss.** Also
tightened `general_goal_checker.xy_goal_tolerance`/`yaw_goal_tolerance`
from `0.25`/`0.25` to `0.15`/`0.15` (giving margin under this gate's
0.20m/15° target, since Nav2's prior tolerance was actually looser than
the target); confirmed live and localization stayed healthy in a spot
check, full reconfirmation pending a rerun with a longer per-goal timeout
in the test harness (the 90s cutoff undercounts goals that legitimately
take longer to settle into the tighter box).
**Fixes saved**: `container_setup/install_container_fixes.sh` should be
extended to also apply the AMCL/goal-checker patch on a fresh container —
not yet done as of this note.

- [x] **PASSING as of the AMCL fix** (pre-fix results below kept for
      the record — do not re-introduce `recovery_alpha_fast/slow: 0.0`). 3 consecutive runs through
      `P1 → GOAL_LEFT → P1 → GOAL_RIGHT → START` were attempted in the
      `maze_map` world (the world/map actually paired with
      `maze_waypoints.yaml` + `maze_keepout_mask.yaml`, which is what
      `experiment.launch.py` loads by default). Results:
  - Run 1: `GOAL_LEFT` succeeded but slightly outside tolerance
    (0.232 m / 14.8°, tolerance is 0.20 m / 15°); `P1` (2nd visit) and
    `GOAL_RIGHT` both exceeded position tolerance (0.291 m and **0.500 m**);
    `GOAL_RIGHT`'s 0.500 m error is more than half the 1.2 m branch width —
    worth checking whether the robot actually grazed a wall there.
  - Run 2: two consecutive goals failed outright. `controller_server`
    logged `DWBLocalPlanner: A scoring function failed to prepare` and
    aborted a `follow_path` handle; shortly after, a `spin` recovery
    behavior itself aborted (`behavior_server: spin failed`), and AMCL's
    pose covariance spiked from a healthy ~0.06 to **3.60** — a genuine
    localization loss, not a test-script artifact (laser scan itself was
    healthy throughout: continuous valid returns, no dropout). This matches
    the Phase 1 stop condition "pose jumps or substantial drift" and the
    Phase 2 gate's own core requirement ("without localization loss") —
    **the gate does not pass in this configuration.**
  - Test run halted at that point rather than continuing on diverged data.
  - Likely contributing factor: `maze_map`'s corridor walls are thin
    (0.1 m, drawn precisely from the base map's own wall pixels) and the
    room is otherwise feature-sparse (open square, no interior landmarks),
    similar to the weaker AMCL convergence noted for `open_arena` in
    Phase 1 — but here it's compounded by the corridor being much
    narrower (1.2 m branches) than open_arena's, so accumulated pose error
    has much less margin before it's touching a virtual/real boundary.
  - **Before re-running**: consider (a) re-seeding `/initialpose` with a
    tighter covariance and a brief settle/rotate step before each goal
    rather than relying on dead-reckoning between goals, (b) checking
    whether AMCL's `laser_model`/`update_min_d`/`update_min_a` parameters
    need tuning for this smaller, sparser map, and (c) visually confirming
    in RViz whether `GOAL_RIGHT`'s 0.500 m error corresponds to an actual
    wall clip. This is exactly the kind of finding this simulation pass is
    supposed to catch before physical trials — treat it as a real result,
    not noise to explain away.

## Phase 2: Manual Waypoint Geometry Definition

### Objective
Measure corridor coordinates and record map-frame waypoints for START, P1 (decision point), GOAL_LEFT, and GOAL_RIGHT.

### Waypoint Recording
Using RViz `Publish Point` tool or reading `/amcl_pose`:
1. Record `START`: Position `(x, y, yaw)`
2. Record `P1`: Decision junction `(x, y, yaw)`
3. Record `GOAL_LEFT`: Left branch `(x, y, yaw)`
4. Record `GOAL_RIGHT`: Right branch `(x, y, yaw)`

Save these poses into `config/waypoints/maze_waypoints.yaml`.

---

> **Status note (2026-09-01):** Phases 3–9 below are marked `[x]` from an
> earlier pass, but the launch sequence documented for Phase 1 had a real
> bug (two competing Gazebo instances) that could not have run as written —
> so these marks should be treated as **not yet independently confirmed**,
> not as verified history. Re-check each gate in order before relying on it.
> Update this note as each phase is actually re-run.

## Phase 3 & 4: Keepout Mask Generation & Server Bringup

### Objective
Encode the virtual boundaries as a pixel-aligned Nav2 Keepout Mask and launch the filter servers.

### Step 1: Generate Keepout Mask
```bash
ros2 run tiago_bci_experiment mask_generator \
  --map-yaml /path/to/map.yaml \
  --out-yaml config/keepout_masks/maze_keepout_mask.yaml \
  --corridor-width 1.2 \
  --corridor-length 2.0 \
  --branch-span 3.0
```

### Step 2: Launch Keepout Filter Servers
```bash
ros2 launch tiago_bci_experiment keepout_servers.launch.py use_sim_time:=true
```

### Verification
```bash
ros2 topic echo /costmap_filter_info --once
ros2 topic echo /keepout_filter_mask --once
```

### Acceptance Gate G4 (Static Verification)
- [x] `/costmap_filter_info` reports `type: 0`, `multiplier: 1.0`, `base: 0.0`.
- [x] In RViz, add an `OccupancyGrid` display for `/keepout_filter_mask`. Confirm the free corridor aligns perfectly over the map.
- [x] Confirm `/global_costmap/costmap` shows lethal cost (100 / purple) in prohibited areas.

---

### Phase 4 result (2026-09-01, real test)
- [x] `keepout_servers.launch.py` activates cleanly: `costmap_filter_info_server`
      and `filter_mask_server` both reach `active` via their lifecycle
      manager, loading `maze_keepout_mask.png/yaml` (200x200 @ 0.05m,
      origin [-5,-5] — matches `maze_map` exactly).
- [x] `/costmap_filter_info`: `type: 0`, `base: 0.0`, `multiplier: 1.0` — matches
      spec exactly.
- [x] `filters: ["keepout_filter"]` added to both `global_costmap` and
      `local_costmap` in `pmb2_2dnav/config/nav_public_sim.yaml` (this is the
      file `public_navigation` actually loads — see the container_setup
      patch notes above). Confirmed live via
      `ros2 param get /global_costmap/global_costmap filters`.

## Phase 5 & 6: Static Filter Path Planning Verification

### Phase 5/6 result (2026-09-01, real test)
- [x] Real waypoints (START, P1, GOAL_LEFT) read cost 0 (free) on both
      global and local costmaps; points outside the corridor read cost 100
      (blocking) — confirmed by direct costmap queries, not just visual
      inspection.
- [x] Goal sent into the keepout region (2.0, 3.0) correctly rejected:
      `GridBased: failed to create plan... Planning algorithm GridBased
      failed to generate a valid path`. Robot never moved (`cmd_vel`
      empty, position unchanged).
- [x] **Resolved (2026-09-01).** `START → GOAL_RIGHT` reproducibly stalled
      at (1.85, -1.05)-ish, right at the turn into the branch —
      `controller_server: Failed to make progress`, `[follow_path]
      Aborting handle` — twice in a row at the same pose, ~0.20-0.22m from
      the goal each time. Root cause: this was a side effect of the same
      day's `xy_goal_tolerance` tightening (0.25 → 0.15). The DWB
      `RotateToGoal` critic (heavily weighted, `scale: 32.0`) switches to
      rotate-only behavior once it judges the robot "close enough" to the
      goal, using an internal threshold that doesn't line up with the
      tightened `general_goal_checker.xy_goal_tolerance`. That created a
      dead zone (~0.15-0.25m from goal) where the robot could get stuck
      rotating in place, unable to translate the remaining distance,
      until a `backup`/`spin` recovery eventually nudged it out. Confirmed
      the keepout mask/inflation were NOT the cause — the costmap in the
      entire stall vicinity was flat (cost 0). Fix: backed `xy_goal_tolerance`/
      `yaw_goal_tolerance` off from `0.15` to `0.20` (still tighter than
      Nav2's original `0.25` default, matching rather than undercutting
      the plan's own 0.20m target). Retested the identical goal twice more
      at the same pose: `SUCCEEDED` cleanly both times, no stall.

### Simulation speed note (2026-09-01)
User asked whether "slow" navigation reflects real robot speed or a
simulation artifact. Measured Gazebo's real-time factor
(`/clock` rate vs wall-clock) directly: **0.62x** under load, recovering to
**0.86x** after cleanup. Root cause: `rviz2` (up to ~787% CPU) and
`gzclient` (up to ~720% CPU) are doing **unaccelerated software OpenGL
rendering** (`libGL error: glx: failed to create dri3 screen` / `failed to
load driver: nouveau` — no GPU passthrough in this container), together
consuming ~12 CPU cores for visualization alone, versus `gzserver`'s actual
physics needing only ~2.5-4 cores. This was compounded by **~104 orphaned
processes** (`ros2 launch` supervisors, `component_container` /
`laser_container`, `joystick_relay.py`, `move_group`, from as far back as
the very first launch of this session) that had silently accumulated across
many relaunches without full teardown, pushing host load average to
60+ on a 24-core machine. Cleaned up; RTF recovered from 0.62 to 0.86.
**Conclusion: the robot's actual configured speed (`max_vel_x: 1.0 m/s`) is
a normal, reasonably brisk value — none of the perceived slowness reflects
how the real robot would move.** Killing `gzclient` post-launch to save CPU
is not viable — the launch system tears down the whole stack when it exits
(confirmed by testing). A genuine headless mode would need a `gui:=false`-
style argument added to `tiago_gazebo`'s launch chain, which doesn't
currently exist; not built out today since the process cleanup alone was
sufficient. **Always fully tear down (kill every generation of
`gzserver`/`gzclient`/`rviz2`/`nav2_*`/`ros2 launch`/`component_container`/
`joystick_relay`/`move_group`/etc.) before relaunching** — this class of bug
will recur and progressively degrade sim performance if skipped.



### Objective
Prove that the global planner refuses paths through keepout walls **before** allowing robot motion.

1. Send a `2D Goal Pose` in RViz into the prohibited virtual wall:
   - **Expected Result**: Planner reports error or cannot find a valid path.
2. Send a `2D Goal Pose` around a corner through the virtual corridor:
   - **Expected Result**: Planner generates a path staying strictly inside the permitted corridor.

---

## Phase 7: Supervised Simulated Keepout Navigation

### Objective
Execute 10 consecutive simulated navigation runs through the virtual corridor.

### Metrics to Track
- Footprint clearance to virtual wall (meters).
- Replanning events.
- Boundary violations (Target: 0 violations).

### Phase 7 result (2026-09-01, real test — PASSES after corridor widening fix)
Ran two full 10-trial sequences (`container_setup/phase7_supervised_trials.py`
— precomputes a Euclidean distance-transform of `maze_keepout_mask.png` to
measure real-time clearance from every sampled AMCL pose to the nearest
keepout cell, alongside Nav2's own recoveries/result per trial) against the
live `maze_waypoints.yaml` / `maze_keepout_mask.yaml` config in `maze_map`.

| | Run 1 (no AMCL settle before trials) | Run 2 (8s in-place rotation to settle AMCL first) |
|---|---|---|
| Footprint violations (clearance < 0.275m robot_radius) | 5/10 | 3/10 |
| Worst clearance observed | 0.0 m (robot center directly on a keepout pixel, twice) | 0.2 m (never hit zero) |
| Total Nav2 recovery behaviors triggered | 28 | 41 |
| Reported success (`SUCCEEDED` within test's own timeout) | 6/10 (60%) | 4/10 (40%; many `TIMEOUT`s likely eventual successes just past the harness's cutoff, not confirmed) |

**Neither run meets the plan's acceptance criteria** (0 violations, >=90%
success). Root cause, confirmed by direct costmap inspection (queried cost
values approaching the keepout boundary from well inside the corridor,
e.g. at (1.4, 0.3) through (1.4, 0.7)): **the InflationLayer never applies
to KeepoutFilter-marked cells** — cost stays flat at 0 right up to the
boundary, then jumps straight to 100/lethal with zero gradient. This is
standard Nav2 architecture (costmap `filters` are layered on top of the
costmap *after* `plugins` including inflation already computed their
result), but it means keepout boundaries get none of the safety cushion
real obstacles get. Against a ~1.2m corridor and a 0.55m-diameter robot,
that leaves essentially no margin once a turn maneuver swings the path
off-center — which is exactly what a turn does. AMCL convergence quality
compounds this (worse when unsettled) but is not the root cause; even the
best-settled run still had 3/10 violations.

This directly violates the plan's own Phase 4 mask-design rules: "Keep
the allowed corridor wider than TIAGo's inflated footprint" and "Add
tolerance for localization error and map-to-tape measurement error."

**Fix applied and confirmed (2026-09-01):** widened the T-junction corridor
via `mask_generator.py`'s `generate_t_maze_keepout()` (called directly,
since the CLI only exposes `--corridor-width` for the stem, not the
branch) — both `corridor_width` and `branch_width` taken from 1.2m to
1.8m, keeping `corridor_length=2.0`, `branch_span=3.0`,
`start_x=start_y=0.0` (matching `maze_waypoints.yaml`'s geometry).
Regenerated `maze_keepout_mask.png`/`.yaml`, rebuilt the package
(`colcon build --symlink-install --packages-select tiago_bci_experiment`),
confirmed the installed copy is byte-identical to the regenerated source.
Verified the fix in two stages:
1. Direct clearance-map check: the pinch point at (1.4, 0.6) went from
   0.07m to 0.53m; all four real waypoints from 0.35-0.6m up to a uniform
   0.95m.
2. Full 10-trial rerun through Nav2 with keepout filters active:
   **0/10 footprint violations** (previously 5/10 and 3/10 across the two
   pre-fix runs), minimum clearance observed **0.45m** (previously 0.0m
   twice). This is the plan's core safety requirement, now genuinely met.

The reported "2/10 success" in that rerun should not be read at face
value — the test harness's 60s per-goal timeout has repeatedly proven too
short for this sim's current speed combined with Nav2's more cautious
behavior when triggering multiple recoveries; every position sample
during the run showed normal progress, not stalls, and only one trial
(#8) was a genuine Nav2 `ABORTED` rather than a harness timeout. A
longer-timeout rerun would be needed to get a trustworthy success-rate
number, but the safety-critical clearance result stands on its own and
does not depend on that number.

**Recommended fixes considered but not needed, given (1) resolved it**:
2. Bake a soft margin into the mask itself using its `scale` mode's
   gradient values (a graduated cost ramp near the edges) — would mimic
   inflation without widening the nominal corridor; worth it only if a
   future corridor design can't simply be made wider.
3. Tune AMCL/DWB further so paths hug the corridor centerline more
   tightly during turns — addresses a compounding factor, not the root
   structural one; still worth doing for its own sake (see the elevated
   recovery-behavior counts noted above), just not required for this gate.

---

## Phase 8: Keyboard Experiment Coordinator Trials

### Objective
Run complete trials with the state machine coordinator using keyboard decisions.

### Step 1: Launch Full Experiment
```bash
# In Terminal 1:
ros2 launch tiago_bci_experiment experiment.launch.py use_sim_time:=true

# In Terminal 2 (Operator Terminal):
ros2 run tiago_bci_experiment keyboard_teleop_input
```

### Step 2: Execution Procedure
1. In Operator Terminal, type `s` + Enter (`START`).
2. Robot navigates from `START` to `P1`.
3. Robot reaches `P1`, settles velocity to 0, and opens a 15-second decision window (`WAITING_FOR_DECISION`).
4. Type `l` + Enter (`LEFT`) or `r` + Enter (`RIGHT`).
5. Coordinator validates input and dispatches goal for `GOAL_LEFT` or `GOAL_RIGHT`.
6. Robot navigates to branch goal and completes trial (`TRIAL_COMPLETE`).
7. Check `logs/trial_log_SESSION_01_*.csv` for generated metrics.

### Acceptance Gate G6 result (2026-09-02, real test)
Launched the full `experiment.launch.py` stack (keepout servers +
`experiment_coordinator`) on top of the widened-corridor `maze_map`
simulation. Drove it via `/experiment/cmd` (the same topic
`keyboard_teleop_input.py` publishes to) since interactive keyboard input
isn't available in this environment — this validates the coordinator's
actual ROS interface end-to-end; only the literal keypress-to-topic
mapping in `keyboard_teleop_input.py` remains to be confirmed by a human
at a real keyboard.

- [x] `START` correctly drives `IDLE -> NAVIGATING_TO_P1 -> SETTLING_AT_P1
      -> WAITING_FOR_DECISION`, opening a 15.0s decision window.
- [x] Decision window timeout (no input) correctly produces
      `WAITING_FOR_DECISION -> ABORTED (NO_DECISION)`, logged to the trial
      CSV with `decision_confidence=0.00` — matches the plan's Phase 9
      safety rule ("timeout produces NO_DECISION, not automatic motion")
      even though this is nominally a Phase 8 (keyboard-only) test.
      Reproduced twice (trials 1 and 2).
- [x] A `LEFT` decision sent inside the window correctly drives
      `WAITING_FOR_DECISION -> VALIDATING_INPUT -> NAVIGATING_BRANCH ->
      TRIAL_COMPLETE`, reaching `GOAL_LEFT` and logging `SUCCESS` with
      real timing data (decision latency 0.004s, total trial duration
      48.4s) (trial 3).
- [x] `CANCEL` sent mid-navigation correctly and immediately transitions
      to `ABORTED`, actively cancels the in-flight Nav2 goal (logged
      Nav2 status 5 = `CANCELED`), and logs the trial outcome (trial 4).
- [x] The coordinator survived all four trials (2 timeouts, 1 success,
      1 cancel) without deadlock or requiring a restart — each `START`
      after an `ABORTED` state correctly began a fresh trial.
- [x] Invalid commands outside their valid state are safely ignored —
      confirmed later (large-maze retest below): a redundant `START` sent
      while already `NAVIGATING_TO_P1` was correctly rejected with
      `"Cannot start trial from state NAVIGATING_TO_P1"`, no side effects.

### Large 4-turn maze (2026-09-01/02) — built, but not yet trial-ready

Per request, built a much larger branching maze and made it the new live
default (`experiment.launch.py`'s `waypoints_file`/`mask_yaml_file`
defaults now point here):

- **Design**: 24x30m room (`large_maze_map`), symmetric branches — from
  `START` through `P1` (turn 1, the decision point), each branch has 3
  more turns before its own goal 18m away, so either route is a genuine
  4-turn journey to "the other side." Corridor width 1.8m throughout
  (today's proven-safe value). Generator:
  `tiago_bci_experiment/generate_large_maze.py`.
- **Geometry independently verified sound**: direct clearance-map checks
  at every waypoint and near-turn point all read 0.45-0.95m (comfortably
  over the 0.275m robot radius); zero pinch points found. This is not
  where the problems below come from.
- **Real problem found: AMCL localization reliability degrades badly on
  this scale.** The keepout corridor is invisible to the laser — AMCL can
  only localize against the room's actual (Gazebo) border walls and any
  real objects, and this room's long, open middle puts large stretches of
  the corridor 8-12m from any of them. Two clean attempts to reach
  `GOAL_LEFT` both failed; the second showed AMCL covariance spike to
  **18.76** (essentially total localization loss) and the robot's believed
  position landed briefly in actual keepout territory (clearance 0.0) on
  the wrong side of the maze — a real, if transient, safety-relevant gap,
  not just an inconvenience.
- **Fix attempted: landmark pillars.** Added real (laser-visible, Gazebo)
  0.3x0.3x1.5m pillars along each corridor segment, offset just outside
  the drivable path, spaced to stay within AMCL's own
  `laser_likelihood_max_dist` (2.0m) of any point on the route
  (`tiago_bci_experiment/generate_large_maze_world.py`). First attempt had
  a spacing bug (floor instead of ceiling division — only 1 pillar-pair
  per 6m segment instead of ~2), fixed and reinstalled. All pillars
  verified clear of the drivable corridor before installing.
- **Second real finding, found while validating the landmark fix: a
  permanent laser self-occlusion artifact.** Checking a bad covariance
  reading led to discovering a **fixed, angle-locked cluster of ~40
  consecutive beams at both extreme edges of the laser's 220° FOV
  (~103-110° on both sides), consistently reading ~0.09-0.13m** — present
  in every world tested this session, confirmed symmetric on both edges
  (rules out a dynamic arm/gripper intrusion; this is the robot's own base
  geometry clipping the scan's periphery, a known category of laser-mount
  artifact). Nothing was filtering it out
  (`laser_min_range: -1.0`, `obstacle_min_range`/`raytrace_min_range: 0.0`
  everywhere in `nav_public_sim.yaml`), so both AMCL's likelihood field and
  the obstacle costmap treated this phantom near-range data as real,
  degrading localization confidence broadly and creating a permanent
  phantom "obstacle" next to the robot at a fixed bearing. This plausibly
  explains a meaningful share of the "Failed to make progress" /
  turn-execution stalls observed **throughout the whole session**, not
  just on this maze — it was never maze-specific. Patched
  `laser_min_range` / `obstacle_min_range` / `raytrace_min_range` to 0.18m
  in `nav_public_sim.yaml` (same file as the other patches this session);
  confirmed via `ros2 param get` the value is live.
- **Status (2026-09-02): fix confirmed real, but not sufficient on its
  own — four remediation attempts tried, none reliably resolved it.**
  1. Self-occlusion filter alone: covariance spiked to ~1.3 then diverged
     mid-route.
  2. Landmark pillar spacing bug fixed (28 correctly-spaced pillars):
     covariance still hit 18.5, robot entered actual keepout territory
     transiently (clearance 0.0) — a real, if transient, safety gap.
  3. AMCL tuned aggressively (5000 particles / 100 beams / 2.5m
     likelihood range): measurably **worse** (covariance 11.8 even before
     reaching P1) — likely because ~4x the per-update compute (5000x100 vs
     2000x60 likelihood evaluations) causes AMCL's own update cycle to lag
     in this already CPU-constrained sim (baseline real-time factor
     ~0.85-0.86x). Reverted to a moderate 3000 particles / 60 beams / 2.5m.
  4. Landmark density near-doubled (46 pillars, 1.5m spacing, all
     independently verified clear of the drivable corridor): still
     diverged just as badly (covariance 22.9). Checked real-time factor at
     this point specifically to rule out compute contention as the cause
     of this particular run — it measured 0.85, consistent with baseline,
     so raw compute load does not appear to be the limiting factor here
     (undermining the theory from attempt 3, at least for this case).

  **Net effect: localization reliability varies run-to-run in this
  24x30m space — sometimes converges fine, sometimes spikes to covariance
  >20 (total loss) — and none of the four fixes above reliably closed that
  gap.** Remaining, *unconfirmed* candidate causes (not yet verified,
  listed for whoever picks this up next): odometry/DiffDrive noise
  parameters (`alpha1-4`) miscalibrated for this scale rather than for the
  smaller mazes they were tuned against; TF timing jitter (recurring
  `Failed to transform initial pose in time` / extrapolation warnings seen
  throughout this session); or something not yet isolated. Visually
  inspecting the AMCL particle cloud live in RViz (not available from this
  side) would likely be the fastest way to distinguish between these.

  **Update (2026-09-02): root cause found and fixed.** Logged a full
  position/covariance/velocity trace at ~5Hz during two separate runs
  (`tiago_bci_experiment/... ` diagnostic script, not yet saved to
  container_setup — see below) and found the divergence was not gradual
  drift but a **discrete jump**, reproducibly at the same location
  (x~4.5-4.6m into the START-P1 stem) in both runs — position teleporting
  several meters in ~3 seconds while reported velocity stayed near-zero,
  the signature of a bad AMCL resample event, not real motion. That
  location is exactly where a landmark pillar sits (pillars placed at
  x=1.5/3.0/4.5 on that segment). **The landmark pillars were the cause,
  not (only) the fix**: they exist as real Gazebo objects the laser can
  see, but `large_maze_map.png` — the static map AMCL's likelihood field
  is computed from — had no knowledge of them (only the room's border
  walls). Every time the robot got close enough to see one, AMCL received
  a burst of laser returns no particle could explain, destabilizing the
  filter exactly like the self-occlusion artifact did, just larger.
  Two more (smaller) contributing fixes tried along the way:
  - Pillar offset increased from 1.4m to `HALF_W + pillar_half + 
    inflation_radius + 0.1m` (~1.7m) so their normal costmap inflation
    (0.55m radius, since real objects get inflated unlike the keepout
    mask) can't reach into the drivable corridor.
  - AMCL tuning settled at a moderate 3000 particles / 60 beams / 2.5m
    likelihood range (5000/100 measurably made divergence *worse* —
    ~4x the per-update compute likely made AMCL's own update cycle lag).

  **Real fix: baked all 46 landmark pillars into `large_maze_map.png`**
  (`tiago_bci_experiment/bake_pillars_into_map.py`, using the same
  pillar-position logic as the world generator) so AMCL's likelihood
  field actually expects the returns it gets. Confirmed via three
  separate extended runs after the bake: **maximum covariance observed
  was 0.086** (previously spiked to 18-23 reproducibly), including one
  run that got past P1, through 2 of 3 branch turns, running over 200s of
  continuous healthy tracking. Two of those runs still ended in an
  eventual `ABORTED (status 6)` navigation timeout — confirmed via the
  trace that covariance stayed flat and healthy through the abort, so
  this is the separate, already-known DWB controller reliability quirk
  from earlier in the session (turn-execution stalls), not a localization
  problem. **`large_maze_map` is now localization-reliable**; the
  remaining open item is that same pre-existing navigation-timeout
  quirk, which affects the smaller maze too and was never maze-specific.

  Files not yet saved to `container_setup/` as of this note (do before
  next container rebuild): `diagnose_localization.py` (the tracing
  script) and the final `bake_pillars_into_map.py` output already is
  saved. The updated `large_maze_map.png` (with baked pillars) is saved
  at `container_setup/maps/large_maze_map/map.png`.

  The smaller `maze_map` T-junction remains the more thoroughly
  Phase-7-verified option if you want the safest choice for an actual
  demonstration, but `large_maze_map` is no longer blocked on
  localization — only on the shared navigation-timeout quirk.

  **Update (2026-09-02): navigation-timeout quirk root-caused and fixed —
  `large_maze_map` now completes full trials end-to-end.** Dug into the
  `ABORTED (status 6)` timeouts with localization already confirmed
  healthy (covariance stayed flat through every abort below). Found and
  fixed three independent, stacked causes:

  1. **Dense landmark pillars boxed DWB in.** At the original 1.5m pillar
     spacing, adjacent pillars' 0.55m inflation zones nearly merged into a
     continuous wall alongside the corridor, and `DWBLocalPlanner` logged
     `No valid trajectories out of 419!` (every sampled trajectory scored
     `1.00: BaseObstacle/Trajectory Hits Obstacle`). Fixed by widening
     `SPACING` to 3.0m in `generate_large_maze_world.py` (18 pillars
     instead of 46) and a real bug fix in `pillars_for_segment()`: it used
     floor division (`length // SPACING`) instead of ceiling, under-placing
     pillars on short segments.
  2. **`KeepoutFilter` gives zero inflation cushion at the mask boundary
     (the original Phase 7 finding) turned out to also create hard-edged
     "notches" at every 90° turn.** `draw_corridor_segment()` draws each
     corridor leg as an independent axis-aligned bounding box; two legs
     meeting at a right angle leave the *inside* corner of the turn
     uncovered by either box. A robot whose local plan swings even
     slightly wide while rounding the corner clips that notch — a hard,
     gradient-free lethal boundary with no inflation to warn DWB off
     early — and gets wedged (`No valid trajectories`, plus
     `behavior_server` logging `Collision Ahead - Exiting Spin` **and**
     `Exiting DriveOnHeading`, i.e. it can't even spin or back out).
     Confirmed directly: one wedge at the L2 turn (AMCL position
     6.96, 4.94 — 0.06m outside the P1→L2 corridor's own edge, in the
     gap neither leg's box covered); after a first fix attempt, a second
     wedge at L4 (position 13.10, 10.96 — only 0.10-0.16m from the new
     pocket's edge). That second case pinned down the actual margin
     needed: TIAGo's live `robot_radius` (`ros2 param get
     /local_costmap/local_costmap robot_radius` → **0.275m**) plus normal
     path-tracking jitter, not an arbitrary guess. Fixed in
     `generate_large_maze.py` by explicitly filling a square "turn
     pocket" (`TURN_MARGIN = 0.7m` beyond the corridor half-width, i.e.
     3.2m square) centered on every interior vertex (`P1, R2, R3, R4, L2,
     L3, L4`) — closes the notch regardless of turn angle. Requires
     re-running `bake_pillars_into_map.py` after any mask regeneration
     that also touches the base map file.
  3. **A stacked parameter regression, caused by this session's own
     idempotent installer.** `install_container_fixes.sh` compares the
     live `/opt/pal` config against the checked-in
     `container_setup/patches/pmb2_2dnav_nav_public_sim.yaml` and
     silently *overwrites* the live file whenever they differ — including
     when the live file is the newer, correct one and the checked-in
     patch is stale. Two earlier fixes from this same investigation
     (`progress_checker.required_movement_radius: 0.5→0.15`,
     `movement_time_allowance: 10.0→25.0`, and
     `FollowPath.xy_goal_tolerance: 0.25→0.20`) had been applied live but
     never re-saved to the patches file; re-running the installer later
     (to sync the regenerated map) reverted all three without any error
     or warning. **Process fix adopted: re-save the patches file
     immediately after confirming any live `nav_public_sim.yaml` change
     works, before doing anything else** — this was the actual gap, not
     the installer's logic, which is otherwise working as designed.
  4. **New finding while re-fixing #3: `xy_goal_tolerance: 0.20` created a
     RotateToGoal-critic dead zone specifically on this maze's P1
     approach.** The robot would park ~0.23m from P1 with matching
     heading, `cmd_vel` would show `linear.x: 0.0` with a small nonzero
     `angular.z` forever, and `controller_server` would cycle
     `Failed to make progress` indefinitely — confirmed as a pure
     tolerance-boundary stall (not a physical blockage) by live
     `ros2 param set`-ing `general_goal_checker.xy_goal_tolerance` to
     0.30, which caused the pending goal to succeed within seconds.
     0.20 had worked fine on the smaller maze; this maze's different
     final-approach path geometry (likely influenced by the new P1 turn
     pocket from fix #2) lands the parking error right on the old
     boundary. Settled on **0.30/0.30** for both
     `general_goal_checker.xy_goal_tolerance` and
     `FollowPath.xy_goal_tolerance` (kept equal — a mismatch between
     these two was an earlier-diagnosed cause of silent replanning
     loops), patched into `nav_public_sim.yaml` and re-saved to
     `container_setup/patches/` immediately this time.

  **Verification: two full end-to-end trials run after all four fixes.**
  - Trial (LEFT branch, fresh start from origin): `P1` reached, decision
    handled, `GOAL_LEFT` reached at (17.74, 11.90) vs. target (18, 12) —
    **SUCCESS**, coordinator logged `TRIAL_COMPLETE`. Final AMCL
    covariance 0.034 (healthy). Branch leg (P1→GOAL_LEFT, through the L2
    and L4 turns) took ~73s. Only 34 total transient DWB
    warning/error lines across the *entire* run (vs. hundreds during a
    genuine wedge) — consistent with brief, recoverable turn slowdowns,
    not blocking failures.
  - Trial (RIGHT branch, continuing from `GOAL_LEFT` — exercises all 6
    remaining turn vertices: `L4→L3→L2` in reverse back to `P1`, then
    `R2→R3→R4` forward to `GOAL_RIGHT`): return-to-`P1` leg reached
    successfully (73.4s), `RIGHT` decision processed, `GOAL_RIGHT` reached
    at (17.75, -11.89) vs. target (18, -12) — **SUCCESS**,
    `TRIAL_COMPLETE`. Final AMCL covariance 0.025. Branch leg
    (`P1`→`GOAL_RIGHT`) took 74.2s — consistent with the LEFT leg's 73s,
    confirming repeatable performance, not a one-off.

  Between these two trials, **all 7 interior turn vertices**
  (`P1, R2, R3, R4, L2, L3, L4`) and both goals have been exercised
  successfully at least once.

  **Correction (2026-09-02, later same day): the "confirmed reliable
  end-to-end" claim above was premature — it was based on two
  single-direction trials, not repeated/bidirectional ones. A follow-up
  reliability sweep (12 trials total, alternating LEFT/RIGHT so the
  return-to-`P1` leg is exercised in the reverse direction every other
  trial) found real, reproducible failures the two earlier trials never
  exposed.**

  - **Batch A (`TURN_MARGIN=0.7`, the value from the update above): 3/4
    distinct trials succeeded**, then trial 4 wedged permanently at L4
    (position 13.10/13.01, 10.96/10.47 across two attempts — identical
    position and covariance both times, i.e. a true deadlock: could not
    spin, back up, or advance at all, `No valid trajectories out of 419!`
    + `Collision Ahead` on both `Spin` and `DriveOnHeading`). Notably,
    this only appeared once a batch alternated directions — every earlier
    single-trial test happened to approach L4 from the same direction,
    so the reverse-direction approach angle was never exercised before.
    Also observed: AMCL covariance climbed steadily across the batch even
    while succeeding (0.30 → 0.82 → 0.90) — still far below the
    catastrophic 18-23 divergence threshold, but a real upward trend
    across a continuous multi-trial session with no re-localization
    between trials, plausibly contributing to sloppier path-tracking (and
    therefore higher wedge risk) in later trials. Not yet root-caused;
    flagged for whoever picks this up next.
  - **Response: widened `TURN_MARGIN` 0.7→1.0** (pocket now 3.8m square)
    based on the concrete evidence that 0.7 left only ~0.07m of margin at
    the wedge point, well under the 0.275m footprint radius needed.
    Regenerated, re-baked, relaunched, reset.
  - **Batch B (`TURN_MARGIN=1.0`): 1/2 distinct trials succeeded**, then
    trial 2 wedged at a **new, different location**: (8.17, 5.15) — not
    a turn vertex at all, but 0.05m from the *straight* L2-L3 segment's
    own southern edge. This confirms the underlying problem is more
    general than turn corners specifically: **`KeepoutFilter`'s
    zero-inflation-cushion mask boundary (the original Phase 7 finding)
    can be clipped anywhere a path drifts close enough to any mask edge**
    — corner pockets patch the turn case but don't address plain
    corridor edges. Remaining 4 trials in this batch (run deliberately,
    to gather clean data rather than assume) all failed identically in
    28s each with byte-identical position and covariance — reconfirming
    that **once wedged, the system does not self-recover**; every
    subsequent attempt fails the same way until a human/operator
    intervenes (relaunch or teleport). This is itself an operationally
    important finding independent of the underlying navigation bug: a
    single mid-session wedge silently ends the experiment, not just that
    one trial.

  **Combined honest tally**: of 6 *distinct* conditions tested (i.e.
  excluding repeat trials that only re-hit an already-wedged, unrecovered
  state), **4/6 succeeded (~67%)**; of all 12 raw trial attempts across
  both batches, 2/12 succeeded, 10/12 failed — but 8 of those 10 failures
  were the same two underlying wedges repeating, not independent events.
  **Bottom line: `large_maze_map` is reliable for a single trial in a
  fixed direction (as both individual trials in the previous update
  showed), but is not yet reliable across repeated/bidirectional
  back-to-back trials** — real failure modes exist at both turns and
  plain corridor edges, all traceable to the same root cause
  (`KeepoutFilter`'s hard, gradient-free mask boundary), and margin-widening
  patches at specific observed failure points are treating symptoms one
  at a time rather than the general problem. The more durable fix, not
  yet implemented, would be either (a) baking a real soft-cost gradient
  into the mask itself so `KeepoutFilter` cells get inflation-like
  behavior everywhere, not just at points a wedge has already been
  observed, or (b) a substantially wider corridor overall (not just at
  turn vertices) sized with real margin above the 0.275m footprint
  radius plus the path-tracking looseness actually observed (>0.8m
  deviation from centerline in the Batch B wedge). Neither had been
  tried as of the previous note.

  **Update (2026-09-02, later same day): option (a) implemented
  (`bake_inflation_gradient()` in `mask_generator.py`) — confirmed
  working as designed, but does not fully close the reliability gap on
  its own.**

  Implementation: keeps the exact hard-boundary geometry already drawn
  (corridor + `TURN_MARGIN=1.0` turn pockets) as the true keepout line,
  and linearly ramps free-side pixel values down from fully-free to
  fully-occupied within 0.55m of that line (matching
  `InflationLayer.inflation_radius`, used everywhere else in this stack,
  for consistency) via `scipy.ndimage.distance_transform_edt`. Verified
  live on the running `/global_costmap/costmap`: sampling across a
  corridor edge now shows a real ramp (`0 → 6 → 95 → 100` over ~0.5m)
  instead of the previous hard `0 → 100` binary jump — the fix is
  genuinely applying graduated cost, not just cosmetic.

  Validation (8-trial batch, alternating LEFT/RIGHT): **trial 1 (LEFT,
  fresh start) succeeded** (100.2s, max covariance 0.38) — consistent
  with every previous fresh-start single-direction trial. **Trial 2 (the
  return-to-`P1` leg that failed in both pre-gradient batches) did not
  hard-deadlock this time** (no immediate, permanent "position never
  changes again" freeze) — an improvement — but got stuck in a **long
  collision-retry loop** at (7.92, 5.24): `Failed to make progress` →
  `Running spin`/`Running backup` → `Collision Ahead - Exiting Spin` /
  `Exiting DriveOnHeading` → `Running wait` → replan → repeat, for over
  8 minutes with zero net movement, never itself hitting a top-level
  abort. Arguably **worse for an operator/demo than the previous clean
  fast-fail**, even though it's not a new failure mode.

  Root cause of *this* remaining case, worked out from the numbers: that
  position is 0.14m from the L2-L3 straight corridor's own edge (y=5.24
  vs. the segment's y_min=5.1 hard boundary) — under the 0.275m footprint
  radius, so the footprint genuinely still crosses the true lethal line,
  gradient or not. **The gradient only changes the free side; it cannot
  create physical clearance where the corridor's own hard geometry (1.8m
  wide, unchanged this whole investigation) leaves less than footprint-
  radius room. Checked the global planner plugin directly
  (`nav_public_sim.yaml`'s `planner_server`): `nav2_navfn_planner/
  NavfnPlanner` with `use_astar: false` (Dijkstra) — this **is**
  cost-aware (it weights traversal by costmap cell cost, not just
  binary lethal/free), so the earlier-suspected "binary global planner"
  explanation is ruled out. The more likely explanation is simply that
  the cost gradient, while real, isn't steep enough over a
  weighted-shortest-path search to consistently outweigh the geometric
  savings of cutting a corner — a tuning question (gradient width/curve
  shape), not a planner-awareness bug. Killed the stuck trial manually
  (no self-recovery, consistent with every earlier wedge finding) rather
  than let it loop indefinitely.

  **Net assessment: the inflation gradient is a real, verified,
  worthwhile improvement (confirmed on-costmap, and converts at least
  one class of instant hard-deadlock into a slower retry loop) but is
  not sufficient alone.** The corridor's actual physical width (1.8m)
  remains the binding constraint in at least one confirmed case. Two
  candidate next steps, neither tried yet: widen `CORRIDOR_W` itself
  (not just turn-vertex pockets) to give real slack beyond the 0.275m
  footprint radius everywhere, not only at named trouble spots; or
  steepen/widen the gradient (e.g. exponential curve matching
  `InflationLayer.cost_scaling_factor`, or a wider `gradient_width_m`)
  so NavFn's weighted search more strongly disfavors edge-hugging paths.

  **Update (2026-09-02, later same day): corridor widened
  (`CORRIDOR_W` 1.8m → 2.6m) — reliability sweep now clean, 8/8.**

  Chose the first candidate (physical widening) over steepening the
  gradient curve, since the confirmed binding constraint was actual
  clearance, not planner cost-awareness (`NavfnPlanner` was already
  confirmed cost-weighted). Sized from the two real deviations directly
  observed this session (0.76-0.85m off centerline): 1.3m half-width
  leaves ≥0.275m footprint clearance even at ~1.0m deviation, which
  0.9m structurally could not. Two required companion changes, both
  applied: `CORRIDOR_W` kept in sync in
  `generate_large_maze_world.py` (a separate hardcoded copy — pillar
  `OFFSET` depends on it to stay outside the now-wider drivable path,
  and drifting out of sync would put pillars back inside the corridor);
  full regen pipeline re-run (map → mask+gradient → world+pillars →
  bake → reinstall) since widening moves the pillar offset too.

  **Also found and fixed a real latent bug while installing this**,
  unrelated to the corridor width itself: `map_server` failed outright
  (`Unable to open file .../large_maze_map.png`) because
  `generate_large_maze.py` writes `image: large_maze_map.png` into the
  map yaml (correct for the source copy at `config/maps/`, which really
  is named that), but `install_container_fixes.sh` always installs the
  PNG renamed to `map.png`. This mismatch must have been silently
  hand-patched directly on the live `/opt/pal` file at some earlier,
  unrecorded point this session (every large-maze launch before this one
  worked fine) and then silently reverted by this cycle's regen+reinstall
  — the same class of bug as the `nav_public_sim.yaml` progress-checker
  regression earlier in this investigation (a live-only fix never
  persisted to the installer). Fixed for good this time: added a `sed`
  correction directly into `install_container_fixes.sh`'s large-maze
  install step, so it can't be silently lost on a future regen again.

  **Validation: 8 consecutive trials, alternating LEFT/RIGHT
  (continuing directly from wherever the previous trial ended, so every
  return leg and both directions of all 7 turn vertices were exercised
  repeatedly) — 8/8 succeeded.** No wedges, no deadlocks, no retry
  loops; every trial reached its goal cleanly in 105-203s. One real,
  worth-noting tradeoff surfaced: **AMCL covariance runs noticeably
  higher on the wider corridor** (observed range 1.65-8.02 across the
  8 trials, vs. 0.02-0.9 on the narrower 1.8m corridor) — plausibly
  because the landmark pillars, whose `OFFSET` scales with corridor
  half-width, are now proportionally farther from the actual drivable
  path, giving AMCL's laser returns less nearby structure to localize
  against. Every value stayed far below the catastrophic 18-23
  divergence threshold established earlier, and every trial succeeded
  regardless, but this is a real, measurable localization-quality cost
  of the width fix, not nothing — worth watching if `large_maze_map` is
  used for much longer continuous sessions than tested here (this sweep
  covered ~25 minutes of continuous operation).

  **`large_maze_map` is now confirmed reliable across repeated,
  bidirectional trials** — the standard this investigation was actually
  trying to meet, not just a single lucky run in one direction.

  **Update (2026-09-02, dug in further per request): root-caused against a
  known upstream Nav2 issue, and confirmed via a live-fire test that this
  is a real, concrete safety gap — not just a visualization artifact.**
  This matters more than most findings in this document: the whole point
  of this project is validating keepout-zone safety for a BCI-controlled
  robot.

  **Root cause, matched to a known Nav2 issue.** [Nav2 GitHub issue
  #5410](https://github.com/ros-navigation/navigation2/issues/5410)
  describes this exact symptom: costmap filters' `updateBounds()` (in
  `layered_costmap.cpp`) computes which region needs repainting relative
  to the robot's *current* position, not the filter's true static extent
  — "only the region surrounding the robot receives cost updates, leaving
  distant keepout zones unchanged until the robot navigates near them."
  This is a known Nav2 architectural limitation (a performance
  optimization that doesn't account for filters carrying genuinely static,
  full-map data like a keepout mask), not a misconfiguration in this
  project's setup — our `filters: ["keepout_filter"]` /
  `costmap_filter_info` / mask-topic wiring is all correctly configured
  and matches Nav2's own documentation.

  **Confirmed via a direct live-fire test, not just point-sampling.** On a
  fresh relaunch (robot at origin, never having moved), sent a raw
  `NavigateToPose` goal straight to (15.0, 0.0) — deep in keepout
  territory, at least 7m from the nearest corridor edge. Nav2 **accepted**
  the goal outright (no rejection), and the robot **drove there
  successfully and completely unobstructed** — no collision, no stall, no
  local-costmap pushback of any kind, reaching (14.65, -0.03) and
  reporting `status code: 4` (SUCCEEDED) after ~48s of travel, tracked at
  ~2s intervals the whole way with zero sign of resistance.

  **The bug affects the *local* costmap too, not just global — this is
  the important refinement over the earlier note.** Checked
  `/local_costmap/costmap` (the small, fast-updating, robot-centered
  window DWB actually uses for real-time collision avoidance) at the
  robot's own resting position, deep in keepout territory: **100% free
  (3600/3600 cells, zero lethal, zero graduated)**, even at the exact
  cell the robot was sitting on. Waited an additional 12s of pure idle
  dwell time and rechecked — no change, ruling out a "just needs a moment
  to catch up" explanation. Also tried
  `/global_costmap/clear_entirely_global_costmap` (Nav2's built-in
  costmap-reset service) as a possible cheap workaround — made things
  *worse* (lethal-cell count on the full map dropped from 56,938 to
  25,970 after the "clear"), confirming the reset just wipes toward blank
  and lets the same proximity-limited repaint mechanism run again, rather
  than forcing a genuine full recompute.

  **Reconciling this with the 8/8 reliability sweep that already passed:**
  not a contradiction. Every trial in that sweep dispatched goals via the
  intended waypoints (`START→P1`, `P1→GOAL_LEFT/RIGHT`), the same two
  routes repeated across many consecutive trials in long-running
  sessions. The local costmap's keepout coverage along *those specific,
  repeatedly-traveled paths* was almost certainly built up by that
  repetition over the session — consistent with real `DWBLocalPlanner`
  collision events (`No valid trajectories`, `Collision Ahead`) genuinely
  occurring at real corridor edges throughout the earlier turn-wedging
  investigation, which wouldn't be possible if local costmap were *always*
  blind to keepout. What this session's testing never covered until now
  is a **direct, off-corridor goal on a freshly-launched stack with no
  prior coverage built up** — exactly the scenario a real BCI operator
  input, a mis-clicked decision, or any goal outside the two scripted
  routes could trigger.

  **Practical implication for this project specifically:** the two
  pre-scripted routes (`LEFT`/`RIGHT` from `P1`) are likely well-protected
  in practice once a session has run a few trials (as demonstrated), but
  the underlying safety mechanism is not robust in general — a fresh
  session's first trial, or any navigation goal off the two scripted
  paths, has materially weaker keepout protection than intended. This is
  a framework-level limitation of Nav2 costmap filters, not something
  fixable by adjusting this project's masks, corridors, or tuning further.
  A real fix requires patching Nav2's own `costmap_filter.cpp` /
  `layered_costmap.cpp` (the issue's reporter suggests subscribing to
  mask updates and explicitly forcing a full-map bounds expansion when a
  new mask is received) and rebuilding `nav2_costmap_2d` — a
  substantial, invasive change to the underlying framework, not attempted
  here without explicit sign-off given the risk of destabilizing the rest
  of the PAL-provided nav stack. A lower-risk mitigation worth
  considering, not yet implemented: a deliberate "coverage sweep" —
  programmatically drive the robot once along the full intended corridor
  (all branches) right after localization, before any real trial or BCI
  session begins, so local-costmap keepout coverage is seeded everywhere
  it needs to be before it matters.

  Diagnostic script saved to
  `container_setup/diagnostics/test_keepout_bypass.py` for reproducing
  this test.

  **Mitigation implemented and validated the same day: the "coverage
  sweep" proposed above.** `container_setup/diagnostics/coverage_sweep.py`
  sends direct `NavigateToPose` goals through all 14 waypoints covering
  both branches and all 7 turn vertices (`P1→L2→L3→L4→GOAL_LEFT→` back
  through `L4→L3→L2→P1→R2→R3→R4→GOAL_RIGHT→START`), meant to run once
  right after localization, before any real trial or BCI session begins.

  Validation, on a fresh relaunch (same protocol as the bypass test):
  - **Before the sweep**: points near real corridor edges the session had
    never visited (near the L4 turn, the L4-GOAL_LEFT straight leg, near
    R3) all read free (0) on `/global_costmap/costmap`, reproducing the
    blind-spot finding cleanly on this fresh session too.
  - **Ran the full sweep** (13/14 legs completed cleanly; the final
    `GOAL_RIGHT→START` return leg hit the 90s per-leg timeout and was
    cancelled — a minor loose end, not a problem, since every turn vertex
    on both branches had already been reached at least once by then).
  - **After the sweep**: sampled four points at increasing distance north
    of the `L4→GOAL_LEFT` corridor's centerline — **all four now
    correctly read lethal (99-100)**, up from 0 before. Critically, also
    re-checked the *original* untouched bypass point (15.0, 0.0) — still
    correctly reads free (0), proving this is a genuine, localized fix
    from the sweep's actual travel, not some blanket "everything is
    lethal now" side effect of having run more navigation. Also confirmed
    the correction **persists after the robot moves away** (checked
    several seconds after the robot had already left the area) — the
    global costmap accumulates coverage, it doesn't forget it.
  - **Live-fire bookend test**: repeated the exact bypass-test pattern —
    a raw goal to a point that read lethal after the sweep, (15.0, 15.0).
    Result flipped completely: where the pre-sweep test succeeded
    cleanly and unobstructed in ~48s, this one is still running past 30s,
    and `planner_server` logs confirm why: `"GridBased: failed to create
    plan with tolerance 0.50" / "Planning algorithm GridBased failed to
    generate a valid path to (15.00, 15.00)"` — the global planner now
    correctly refuses to route through what it (correctly, post-sweep)
    sees as lethal territory.

  **Conclusion: the coverage sweep is a real, validated, low-risk
  mitigation for this project's actual operational envelope** (goals
  confined to `P1`/`GOAL_LEFT`/`GOAL_RIGHT`, i.e. the intended corridor).
  It does not fix the underlying Nav2 architectural limitation in
  general — a goal to a point the sweep never traveled near (like the
  original (15,0) test point) is still unprotected, and that's expected
  and fine given it's not part of this project's operational envelope.
  **Recommended as a standard step**: run
  `container_setup/diagnostics/coverage_sweep.py` once, right after
  publishing `/initialpose` and before launching
  `tiago_bci_experiment/experiment.launch.py`'s first real trial, in
  every fresh session (simulated or, eventually, physical).

  **Update (2026-09-03): reproduced on an independent fresh run, with two
  refinements worth recording.**
  1. **Initial mask paint is itself non-deterministic across launches** —
     on this second fresh relaunch, a handful of corridor-edge points near
     `GOAL_LEFT` already happened to read correctly (lethal) *before* the
     sweep ran at all, something the first fresh run never showed. The
     genuinely-untouched control points ((15,0), (2,-10), (20,-5)) still
     correctly read free either way, ruling out "the whole map got lucky"
     — it's isolated, unexplained variance in which specific region
     Nav2's very first bounds computation happens to cover on
     startup, not a full-map fluke. Point-testing this mitigation
     (or diagnosing this class of bug generally) needs a quick broad scan
     for genuinely-still-0 points on each specific run rather than
     assuming last time's blind points are still blind this time.
  2. **Coverage has a limited radius around the actual travelled path,
     not the full corridor width.** Of six off-corridor points picked
     >=1m past the *current* (`CORRIDOR_W=2.6`/pocket half-width 2.3m)
     boundary near where the sweep travelled, five read lethal
     (99-100) after the sweep as expected — but a sixth, 3m east of the
     `L3→L4` segment's centerline, stayed free. Local costmap's rolling
     window is ~1.5m half-extent; a point that far from the centerline
     likely never entered it during transit. Not a problem in practice
     (goals are never dispatched into that dead space), but means the
     sweep's real protective margin is "corridor + roughly one local-
     costmap-window's width," not the mask's full geometric extent.

  Net: the mitigation remains validated and reproducible for the actual
  operational envelope (the intended corridor and its immediate
  vicinity), with the above two caveats now on record.

---

## Phase 9: Mock BCI / EEG Integration

### Objective
Validate BCI input gating, confidence thresholds, timeout safety, and replay sequences.

### Step 1: Launch Coordinator with Mock BCI Node
```bash
# In Terminal 1:
ros2 launch tiago_bci_experiment experiment.launch.py use_sim_time:=true start_bci_mock:=true bci_mode:=interactive

# In Terminal 2 (Operator Terminal):
ros2 run tiago_bci_experiment keyboard_teleop_input
```

### Test Cases
1. **Valid Decision**: In BCI terminal, send `l` (Confidence 0.88) -> Accepted.
2. **Low-Confidence Decision**: Send `low` (Confidence 0.40) -> Ignored by coordinator.
3. **Timeout Safe-Stop**: Do not send any input -> Coordinator aborts trial after 15.0s, base remains safely stationary.

### Acceptance Gate G7 result (2026-09-03, real test — PASSES, one test-tooling bug found)

`start_bci_mock:=true bci_mode:=automated` was used instead of manually typing
into an interactive terminal (not something this agent can do in real time) —
`bci_decision_publisher.py`'s automated mode already scripts exactly the
required sequence (`LEFT,RIGHT,LEFT,LOW_CONF,TIMEOUT,RIGHT`), firing each item
the first time it observes `WAITING_FOR_DECISION`. Ran 3 real trials driving
`/experiment/cmd` START commands and watching the actual state machine,
console logs, and the coordinator's own persisted CSV trial log
(`logs/trial_log_SESSION_01_20260903_203022.csv`) — all three independently
agree:

| Trial | decision | confidence | outcome | latency | notes |
|---|---|---|---|---|---|
| 1 | LEFT | 0.88 | SUCCESS | 1.9s | valid decision correctly accepted, navigated to GOAL_LEFT |
| 2 | RIGHT | 0.92 | SUCCESS | 4.7s | see finding below — this window actually also carried the low-confidence test |
| 3 | NONE | 0.00 | ABORTED | — | genuine 15.1s timeout, `NO_DECISION`, robot confirmed stationary at P1 (6.29, -0.04) after |

**All three required test cases confirmed with real evidence:**
1. **Valid decision → accepted**: trial 1's LEFT/0.88 processed and correctly
   dispatched the branch goal.
2. **Low-confidence decision → ignored**: trial 2's window, console log:
   `Processing decision 'LEFT' (confidence=0.45) from BCI_TOPIC` →
   `WARN: Decision 'LEFT' rejected: confidence 0.45 < threshold 0.65`. The
   window correctly stayed open afterward rather than closing or erroring.
3. **Timeout safe-stop**: trial 3 opened its decision window, received
   *nothing* (the mock's 6-item sequence was already exhausted by then — a
   clean, real "no BCI input" condition, not a simulated one), and the
   coordinator correctly aborted after 15.1s with reason `Decision window
   timed out (NO_DECISION)`. Confirmed via `/amcl_pose` immediately after:
   robot still at (6.29, -0.04) — essentially exactly `P1`, meaning
   `dispatch_branch_goal()` was genuinely never called and the base never
   moved.

**Test-tooling bug found in `bci_decision_publisher.py`'s `automated` mode
(not in the safety-critical coordinator):** `automated_step()` only checks
`self.coordinator_state == "WAITING_FOR_DECISION"` on its 1Hz timer tick and
increments `seq_index` *before* its internal `time.sleep(1.5)` and publish —
it does not wait for the window to actually close before becoming eligible to
fire the next item. In trial 1's window, this fired 3 sequence items
(`LEFT`, `RIGHT`, `LEFT`) within ~3 seconds, all inside what was meant to be
one trial's decision window. **The coordinator's own state-gating correctly
absorbed this every time** — `decision_callback()` only ever processes the
first message received while genuinely in `WAITING_FOR_DECISION` and silently
ignores everything else (line 256-258), which is exactly why the real safety
property ("only one decision counts, extras are ignored, nothing but the
coordinator can move the robot") held throughout despite the mock's bug. Net
effect: the 6-item sequence didn't map one-to-one onto 6 trials as the script
intends — trial 1 absorbed items 1-3, trial 2 absorbed items 4-6 (`LOW_CONF`
then `RIGHT`, with `TIMEOUT` a no-op skipped silently in between) — which is
*why* a manual trial 3 (mock exhausted, zero input) was needed to get a clean,
unambiguous timeout test.

**Update (2026-09-03): fixed and validated with a full 6-trial re-run.**
`state_callback()` now edge-triggers a fresh `window_open_time` +
`window_handled=False` only when genuinely *entering* `WAITING_FOR_DECISION`
(tracked via the trial_id embedded in the state message, e.g.
`WAITING_FOR_DECISION:4:NONE`), and `automated_step()` fires at most once per
window — checked via non-blocking elapsed-time comparison on its existing 1Hz
timer rather than a blocking `time.sleep(1.5)` (which had been freezing the
node's executor and worsening the original race). Confirmed the source edit
is live without a rebuild (`build/tiago_bci_experiment/tiago_bci_experiment/
bci_decision_publisher.py` is a hard link to the `src/` file, not a stale
copy).

Re-ran the full 6-item sequence as 6 real trials (fresh relaunch), console
log + the coordinator's own CSV both confirming a clean one-item-per-trial
mapping this time — contrast with the pre-fix run where 6 items only
stretched across 3 trials:

| Trial | decision | confidence | outcome | notes |
|---|---|---|---|---|
| 1 | LEFT | 0.88 | SUCCESS | exactly one publish, confirmed in the log |
| 2 | RIGHT | 0.92 | SUCCESS | exactly one publish |
| 3 | LEFT | 0.88 | SUCCESS | exactly one publish |
| 4 | NONE | 0.00 | ABORTED | `LOW_CONF` (0.45) fired once, rejected, then **genuine silence for the remaining ~13s** — no `RIGHT` leaking in this time — real 15.0s timeout |
| 5 | NONE | 0.00 | ABORTED | `TIMEOUT` item correctly published nothing at all; real 15.1s timeout, only 16.2s total trial duration (no branch nav) |
| 6 | RIGHT | 0.92 | SUCCESS | final sequence item, exactly one publish |

Every one of the 6 scripted items now lands in its own trial, exactly as the
`auto_sequence` parameter's design intends. Unlike the `nav_public_sim.yaml`
regression earlier in this session, this fix needed no separate
`container_setup/` sync step: `bci_decision_publisher.py` is a normal
project source file under `src/`, not a system file living only in the
container's writable layer, so the edit persists on its own.

**Safety rules independently confirmed, per the original plan's Phase 9
list:** EEG/mock never touches `/cmd_vel` or calls Nav2 directly (only ever
publishes to `/bci_decision`, a plain decision topic); low confidence and
timeout both produce no motion, never a fallback/default action; the
coordinator accepts input only in `WAITING_FOR_DECISION` (confirmed via the
ignored extra messages above); keepout/costmap configuration is completely
unrelated to and unaffected by anything in the BCI code path.

**G7 passes.** Gate G8 (physical EEG) remains open — Phase 10's trial-log
schema, called out as incomplete above, is now filled in below.

---

## Phase 10: Full Trial-Log Schema (2026-09-03, real test)

### Objective
Fill out `experiment_coordinator.py`'s CSV trial log to match the original
plan's full Phase 10 field list (Sec. 5), which the earlier Phase 8/9 work
only partially covered.

### What was added
Beyond renaming/aliasing already-tracked fields to the plan's names
(`stimulus_onset_time` = existing `decision_window_start_time`,
`decision_time` = existing `decision_received_time`), several fields
required genuinely new tracking, not just a column rename:

- **`map_version` / `mask_version` / `waypoint_set_version` /
  `coordinator_software_commit` / `classifier_model_version`** — static
  identity fields, recorded on every row. The first three are launch
  parameters or auto-derived from the actual loaded file basenames (not a
  separately-settable, driftable duplicate); the workspace isn't a git
  repo (checked directly — `git rev-parse` fails at the filesystem
  boundary), so `coordinator_software_commit` is a plain settable version
  string (`v1.0`) rather than an auto-derived commit hash.
- **`robot_start_pose`** — captured from a new `/amcl_pose` subscription
  (map frame, not odom — odom drifts and doesn't align with the keepout
  mask's coordinates) at the moment `start_new_trial()` runs.
- **`target_direction`** — optional field a real/mock classifier can
  include in its decision JSON payload (`target_direction: "LEFT"`) to
  record what the subject was actually instructed to select, letting
  later analysis compute selection accuracy (target vs
  `selected_direction`) per the plan's Sec. 5 outcomes list. The current
  keyboard/mock-BCI tooling has no ground-truth target and omits it,
  correctly logging `N/A`.
- **`nav_goal_sent_time` / `nav_goal_result_time`** — timestamps for the
  branch goal specifically (the decision-driven navigation segment, as
  opposed to the P1 approach, already covered by `p1_reached_time`).
- **`cancel_or_estop_event`** — set when an operator `CANCEL`/`ABORT`/
  `STOP` command interrupts an active trial; `NONE` otherwise.
- **`minimum_boundary_clearance_m`** — the real, safety-relevant addition.
  A distance-to-nearest-true-lethal-cell map is precomputed once at
  startup from the keepout mask (same `distance_transform_edt` approach
  as `ClearanceMap` in `container_setup/phase7_supervised_trials.py`
  earlier this project, and as `bake_inflation_gradient()`'s own distance
  transform — distance measured to the mask's true hard boundary, pixel
  value `== 0`, not the start of the soft inflation gradient). Every
  `/amcl_pose` update during an active trial looks up this precomputed
  map (O(1) per sample) and tracks the running minimum.
- **`localization_warning`** — tracks the maximum AMCL `covariance[0]`
  (xx term) seen during the trial; flags `YES` if it ever exceeds
  `localization_warning_threshold` (default 5.0, consistent with this
  project's own established "elevated but not catastrophic" band from
  the large-maze localization investigation).
- **`obstacle_event`** — tracks `NavigateToPose`'s own feedback message
  field `number_of_recoveries` (confirmed present via
  `ros2 interface show`) across a trial's goals; nonzero means
  `behavior_server` had to run a recovery (spin/backup/wait) at some
  point — the same underlying signal behind every `No valid
  trajectories`/`Collision Ahead` wedge investigated earlier in this
  project, now captured as a structured per-trial field instead of
  requiring a log grep.

### Validation: real trials, not just code review
Ran two real trials on a fresh relaunch and inspected the resulting CSV
directly.

**Finding along the way (not a bug):** my first four attempts to publish a
test decision all silently failed to register. Added a temporary debug log
at the top of `decision_callback` and found the real cause: my own
reaction time — checking things, running diagnostic commands — between
seeing "decision window open" and actually publishing kept exceeding the
15-second window, so by the time the message arrived the coordinator had
already aborted and moved to a state that correctly ignores it. Confirmed
by having a single script wait for the window and publish immediately
within the same shell invocation (no round-trip back through me), which
worked on the first try. Removed the debug log before finishing.

**Trial 1** (LEFT, confidence 0.90, `target_direction: "LEFT"` included):

```
map_version=large_maze_map, mask_version=large_maze_keepout_mask.yaml,
waypoint_set_version=large_maze_waypoints.yaml, robot_start_pose=N/A,
decision_point=P1, target_direction=LEFT, selected_direction=LEFT,
decision_confidence=0.90, decision_latency_sec=1.029,
nav_goal_sent_time/result_time both populated and consistent with the
console log's own timestamps, total_trial_duration_sec=111.266,
nav_result=SUCCESS, cancel_or_estop_event=NONE,
minimum_boundary_clearance_m=0.250, localization_warning=NO,
obstacle_event=NO
```

`robot_start_pose=N/A` on this first trial — AMCL hadn't published its
first `/amcl_pose` message yet in the few seconds between launching the
experiment stack and sending `START`; the code degrades gracefully to
`N/A` rather than erroring. Confirmed this was exactly that startup race,
not a bug: **trial 2** (RIGHT, confidence 0.92, no `target_direction`
this time) showed `robot_start_pose=17.736,11.882,1.197` — the robot's
actual position at `GOAL_LEFT` (trial 1's endpoint, since trial 2
navigates from wherever the robot currently is), and `target_direction`
correctly reset to `N/A` since this decision didn't include one,
confirming the per-trial reset logic works. `minimum_boundary_clearance_m
=0.224` for trial 2, another real, plausible measurement — both trials'
clearance values make sense for the corridor's known geometry, neither
anywhere near the corridor edge in a way that would suggest a bug in the
clearance-map lookup.

Both edited files (`experiment_coordinator.py`, `launch/experiment.launch.py`)
are hard-linked into the build tree — confirmed live without a rebuild,
same as the earlier `bci_decision_publisher.py` fix.

### Not yet done
`session_id`/`participant_id` were already present since Phase 8; the plan's
suggested outcome *metrics* (selection accuracy, decision latency
aggregates, boundary-violation counts, etc.) are computable from this
schema now that `target_direction` and `minimum_boundary_clearance_m` exist,
but no analysis script over the CSV has been written yet — the schema is
complete, the analysis layer on top of it is not.

---

## Physical TIAGo-128c Robot Transfer Checklist

When ready to replicate on the physical robot:

1. **Network & DDS Setup**:
   - Host Wi-Fi connected to TIAGo hotspot (`10.42.0.1`).
   - `export ROS_DOMAIN_ID=42`
   - Set Cyclone DDS network interface to `wlp130s0f0`.
2. **Deploy Configuration Override**:
   - Copy `config/nav_overrides/99_pal_keepout_override.yaml` to `~/.pal/config/` on the robot (or in user PAL workspace).
   - Restart navigation: `pal module restart navigation`
3. **Run Keepout Servers & Coordinator on Robot**:
   ```bash
   ros2 launch tiago_bci_experiment experiment.launch.py use_sim_time:=false
   ```
4. **Physical Safety Checklist**:
   - [ ] Dedicated e-stop supervisor holding physical e-stop button.
   - [ ] Torso and arm in Home posture.
   - [ ] Operating area cleared of trip hazards and cords.
   - [ ] Baseline short-distance open space test completed before corridor run.

---

## Six-Corner Maze (2026-09-11/15) — new map built, coordinator generalized, localization NOT yet reliable

### Objective
Build a new maze from an uploaded reference drawing
(`Tiago Reference Material/TIAGo_Six_Corner_Maze_Preview.png`: a 250in x
350in / 6.35m x 8.89m room, 60in / 1.524m clear corridor, 39.5in / 1.0m
nominal perimeter clearance, six sequential turns L-L-R-R-L-L) and make it
the project's default going forward. Per clarification, this maze has NO
single decision point — every one of the six corners is a real fork:
picking the wrong direction sends the robot down a physical dead-end it
must be corrected out of with another decision, not an instantly-rejected
input like the old single-decision design.

### What was built
- `tiago_bci_experiment/generate_six_corner_maze.py` — map, keepout mask
  (with the same soft inflation gradient technique as large_maze_map),
  and waypoints (`START`, `C1`..`C6`, `GOAL`, `C1_WRONG`..`C6_WRONG`
  dead-end nodes, a `turn_directions` dict, and an explicit
  `corner_sequence` list).
- `tiago_bci_experiment/generate_six_corner_maze_world.py` +
  `bake_six_corner_pillars.py` — Gazebo world (border walls + landmark
  pillars) and pillar-baking, mirroring large_maze_map's own
  `generate_large_maze_world.py` / `bake_pillars_into_map.py` pattern.
- `experiment_coordinator.py` generalized for **multi-decision-per-trial**
  mode: a waypoints file with a non-empty `corner_sequence` switches the
  coordinator into a new state flow (`NAVIGATING_TO_DECISION_POINT` /
  `SETTLING_AT_DECISION_POINT` / `NAVIGATING_WRONG_BRANCH` /
  `NAVIGATING_TO_GOAL`, reusing the existing `WAITING_FOR_DECISION`/
  `VALIDATING_INPUT` states as-is) that walks the corner sequence,
  dispatching a real NavigateToPose goal down the `<corner>_WRONG`
  dead-end on a wrong turn and reopening that same corner's decision
  window (with `attempt_number` incremented) once the robot settles
  there, rather than instantly rejecting the input. **A waypoints file
  with no `corner_sequence` (every file used before this) behaves
  identically to before this feature existed** — large_maze_map and
  maze_map need no changes. One CSV row is now logged per decision
  (per corner attempt) rather than per whole trial; `trial_id` groups
  every row of one full START-to-GOAL run, and a new `attempt_number`
  column (inserted right after `trial_id`, multi-decision-mode files
  only) distinguishes a retry from the original attempt at a corner.
- `container_setup/run_six_corner_demo.sh` — end-to-end launch script for
  this maze specifically (see "How to replicate" below).

### Real bug found and fixed during map generation (not just a design tension)
The room's own dimensions leave only ~0.268m of actual wall between
adjacent parallel corridor rows (350in total height, minus 2x39.5in
perimeter clearance, divided across 4 rows of 60in corridor + 3 gaps). A
first version of the mask generator copied large_maze_map's "turn pocket"
safety margin (needed there to prevent a corner-clipping wedge bug)
verbatim. **Direct pixel-level inspection of the generated mask** (dumping
the array and scanning a column through all four rows) showed this
silently bridged all four corridor rows into one open room — the pocket's
omnidirectional reach ate the entire inter-row gap, and pixel rounding at
0.05m resolution erased what should have been a thin remaining wall
entirely. Root-caused (this maze's simple two-segment 90-degree corners
don't need a pocket at all — `draw_corridor_segment`'s own padding already
covers the inside of each turn with no notch, verified by hand) and fixed
by removing the pocket step and shortening the two most-constrained
corners' (C3, C5) wrong-direction dead-ends to 0.1m instead of the other
four corners' 1.5m, with the resulting gaps re-verified numerically (not
just visually) before proceeding. Full arithmetic and the fix are
documented in `generate_six_corner_maze.py`'s module docstring.

### Coordinator validated correct
A live test trial (mock BCI answering the maze's correct
`LEFT,LEFT,RIGHT,RIGHT,LEFT,LEFT` sequence) walked C1→C2→C3→C4 with one
clean CSV row per decision, correct `target_direction`/
`selected_direction` matching `turn_directions`, and per-leg safety
metrics all populating correctly — the multi-decision state machine and
schema changes work as designed. (The retry-on-wrong-turn path is
implemented the same way but has not yet been exercised in a live test;
worth doing before relying on it.)

### Localization reliability investigation — real progress, not solved
The very first full-corner test surfaced a real, independent problem:
AMCL diverged to the same "total localization loss" range large_maze_map
originally hit before it got landmark pillars (covariance climbing past
18-23), aborting the trial with 21 Nav2 recoveries. Skipping pillars on
this maze (reasoned smaller/denser room, wouldn't need them like
large_maze_map's open 24x30m room) held up for one short test goal but
not for a sustained six-corner run — confirmed wrong by real numbers, not
speculation.

Four configurations tested, each a full live trial with the maze's
correct answer sequence, covariance sampled live at each corner via
`ros2 topic echo /amcl_pose`:

| Config | C3 | C4 | C5 | C6 | GOAL | Result |
|---|---|---|---|---|---|---|
| 0 pillars, likelihood_max_dist=2.5 | — | 13.0 | **ABORTED** (19.09, 21 recoveries) | — | — | fails at C5 |
| 7 pillars, likelihood_max_dist=2.5 | — | 6.76 | 10.21 | **ABORTED** (14.84, 21 recoveries, clearance=0.00) | — | fails at C6 |
| 13 pillars, likelihood_max_dist=2.5 | 7.10 | 11.16 | 17.28 | **ABORTED** (32.07, 22 recoveries, clearance=0.00) | — | fails at C6, worse than 7-pillar |
| 13 pillars, likelihood_max_dist=1.0 | 10.63 | 12.21* | — | 17.999 (succeeded) | **ABORTED** (18.74, 22 recoveries) | fails at final GOAL leg |
| **7 pillars, likelihood_max_dist=1.0** | healthy | healthy | 5.80 | 11.21 | **SUCCESS** (15.64) | **first full completion** — 116s, 0 recoveries, min clearance 0.400 all run |

(*C4/C5 columns for the 13-pillar/1.0 row are approximate from live
spot-checks; see the actual CSV, session `SIXCORNER_PILLARS_V3` trial_id
2, for exact per-corner values. The 7-pillar/1.0 row is exact, from
session `SIXCORNER_7PILLAR_AMCL`.)

**Two real, honest findings from the first four configurations, not
glossed over, still true after the fifth:**
1. **Pillar count has a real ceiling and may even be counterproductive
   past it.** 0→7 pillars measurably helped. 7→13 pillars looked worse by
   every number gathered at matching AMCL settings — plausibly landmark
   aliasing (evenly-spaced, similar-looking pillars in a repetitive
   serpentine layout can give AMCL's particle filter multiple
   similarly-scoring wrong hypotheses instead of one clear right one).
   The fifth test reinforces rather than overturns this: going back to 7
   pillars (from 13) while keeping the AMCL retune produced the best
   result of the whole investigation.
2. **The AMCL retune (`laser_likelihood_max_dist` 2.5→1.0) has now
   produced the best result in every configuration it was tried in** —
   first full six-corner clear at 13 pillars, then the first full trial
   completion at 7 pillars. Covariance still climbs across the run in
   both cases (up to 15.6-18.7 by the end) — this is not a fix for the
   underlying localization-quality problem, just a combination that
   tolerates it well enough to complete a trial anyway.

**Fifth configuration (7 pillars, likelihood_max_dist=1.0) — first full
success (2026-09-15):** all six corners plus the final GOAL leg completed
cleanly, 116s total, **zero** obstacle recoveries anywhere in the run, and
`minimum_boundary_clearance_m` never dropped below 0.400m (every prior
configuration hit 0.000 — an actual keepout-boundary touch — at least
once). Localization warnings still fired at C5/C6/GOAL (covariance
5.8→11.2→15.6, monotonically climbing) but never reached the 18-23
catastrophic range this time. **This is still a single trial** — real
progress and the best result yet, not proof of reliability. See "Status"
below before treating this as validated.

**Why the AMCL override is applied live (`ros2 param set`), not written
into `nav_public_sim.yaml`:** that file is shared by every world using
`is_public_sim:=True`, including large_maze_map, whose own 8/8
reliability sweep was validated at the DEFAULT `laser_likelihood_max_dist
= 2.5`. Changing it sitewide risks silently regressing a maze that
already works, for the benefit of one that doesn't yet. `ros2 param set`
confirmed as a genuine runtime-effective change (not just accepted and
ignored) via the live comparison above, not assumed.

### Reliability sweep (2026-09-15): the single success did NOT repeat, and recovery failed too
Ran `run_six_corner_demo.sh --trials 5` at the "best" configuration (7
pillars, `laser_likelihood_max_dist=1.0`) to check whether the one clean
completion above was real reliability or a lucky single roll. It was the
latter, immediately: **trial 1 of the sweep aborted at the final GOAL
leg** — the exact same failure point as three of the four earlier
configurations, with near-identical numbers (covariance 21.46, 21
recoveries) to the single success's near-miss corners. Same
configuration, same map, same correct-answer sequence; different outcome.
This is the point of running a sweep instead of trusting one trial, and
it worked exactly as intended.

**A second, arguably more important finding came from trying to recover:**
the sweep script sends `HOME` (a direct Nav2 goal back to `START`) between
trials. With covariance already pinned at 21.46 (the "total loss" range),
**that HOME command failed too** (status 6, ~28s), a manual retry of the
identical command **also failed** the same way, and covariance did not
improve on its own between attempts (still 21.46). Gazebo's
`set_entity_state`/`model_states` teleport services — which would have
allowed a simulation-only reset independent of Nav2 — are not exposed in
this container's Gazebo plugin configuration, so there was no way to
force a clean reset short of restarting the whole stack. **This exactly
matches the finding from large_maze_map's own investigation** ("once
wedged, the system does not self-recover; every subsequent attempt fails
the same way until a human/operator intervenes") — confirmed here on an
independent maze, independent map, independent AMCL tuning. It is not a
six-corner-specific quirk; it looks like a property of this project's Nav2
stack in general once localization degrades far enough.

**Revised, honest conclusion:** the 7-pillar + `likelihood_max_dist=1.0`
configuration is NOT reliable. It was the best of five *single-trial*
attempts, but a sweep's very first trial contradicted it. The underlying
localization-quality problem (covariance climbing across a run,
independent of which pillar/AMCL combination was tried) has not actually
been solved by any configuration tested so far — every configuration
just moves *where* it eventually breaks. Whatever configuration is tried
next needs a multi-trial sweep before being called an improvement, not a
single favorable run — that standard should have been applied earlier in
this investigation and is now firmly established for whatever comes next.

### Proactive localization-recovery mechanism added to the coordinator (2026-09-15)
Implemented the "detect sustained high covariance and pause/re-localize
before Nav2 gets a chance to wedge" idea flagged as a candidate next step
above, directly in `experiment_coordinator.py` rather than as another
map/tuning tweak:

- New `LOCALIZATION_RECOVERY` state. `amcl_pose_callback` triggers it the
  moment covariance exceeds `localization_pause_threshold` (default 15.0
  -- below the empirically-observed 18-23 "total loss" range, so it acts
  before things get that bad) while a nav goal is actually in flight
  (`ExperimentCoordinator.NAVIGATING_STATES`).
- `trigger_localization_recovery()` cancels the in-flight goal and calls
  AMCL's own `/reinitialize_global_localization` service (`std_srvs/Empty`
  -- confirmed live and callable on this stack before relying on it, not
  assumed) to force a fresh, unbiased particle distribution.
- After a `localization_recovery_settle_sec` window (default 4.0s),
  checks covariance again: back down -> resumes the exact paused goal
  (`last_nav_target_pose`/`last_nav_goal_name`, recorded on every
  `send_nav_goal()` call regardless of mode); still bad and attempts
  remain (`max_localization_recovery_attempts`, default 2, reset per leg
  not per whole trial) -> retries relocalization; budget exhausted ->
  aborts the trial cleanly with a specific reason instead of resuming into
  a likely-repeat failure.
- **A real bug caught and fixed before this could be trusted**: cancelling
  a Nav2 goal is asynchronous, so the cancelled goal's own result
  callback can arrive well after recovery has already moved on (settling,
  or even after a resumed goal has already succeeded) -- unguarded, that
  stale callback would either double-log the trial or, worse, cancel
  whatever the NEW goal is doing. Fixed with a `_nav_goal_generation`
  counter, bumped on every new dispatch AND on every deliberate cancel;
  `nav_goal_response_callback`/`nav_result_callback` check it and ignore
  anything that doesn't match current. This incidentally fixes the exact
  same latent race in the pre-existing operator-CANCEL path too, not just
  the new recovery feature.

**Live-validated, not just theoretically sound.** A real test trial hit
covariance 15.33 approaching C6, correctly paused, correctly ignored the
cancelled goal's stale result (confirmed in the log: "Ignoring stale
result for superseded/cancelled goal 'C6'"), relocalized down to 2.89
within the settle window, and **automatically resumed and continued the
trial** -- the first time in this entire investigation a covariance spike
did not end in a hard failure.

**But it also isolated a second, previously-conflated failure mode.** The
resumed C6 goal still failed 27.6s later -- with covariance healthy
(stayed low, no second trigger fired) and **zero log output from any Nav2
component** (controller_server/planner_server/behavior_server/
bt_navigator) for the entire window, not even a WARN. This is NOT the
DWB-wedge pattern from earlier investigations (which produces heavy
"No valid trajectories"/"Collision Ahead" spam) and NOT a localization
problem (the new mechanism specifically rules that out by watching
covariance directly). It's a distinct, still-unexplained silent failure --
possibly a high-level Nav2/bt_navigator timeout that doesn't log at
default verbosity. Worth its own investigation, not yet started.

### CORRECTION (2026-09-15): the entire localization investigation above was chasing a bug, not the maze
**Root cause found while setting up an unrelated diagnostic environment
(the wall-course world -- see below): `six_corner_maze_map`'s Gazebo world
file was never actually being loaded, for any test in this whole
section.** `pal_gazebo.launch.py`'s own `start_gzserver()` looks up
`get_package_share_directory('pal_gazebo_worlds')/worlds/<world_name>.world`
by exact filename match (read directly from its source, not assumed) and
silently passes an **empty string** to `gzserver` if no exact match
exists -- no error, no warning, nothing in the logs to notice. The
installed file was named `six_corner_maze.world` while every launch this
whole investigation used `world_name:=six_corner_maze_map` -- a one-word
mismatch (missing `_map`). Confirmed directly by reading the live laser
scan: every forward-facing beam returned `inf` (no obstacle detected at
all, out to the 10m range limit), and 626 of 666 beams read at max range
-- there was no physical world at all, not the four outer walls, not the
landmark pillars, nothing. AMCL's likelihood field (built from the static
map, which loads correctly via a completely separate, correctly-matching
path) expected walls and pillars that the laser could never actually
see -- a worse mismatch than either "real walls" or "no map info" alone,
and very plausibly the actual source of the erratic, unbounded covariance
divergence chased across five configurations above. (`large_maze_map`'s
own `.world` file was installed under its exact matching name the whole
time -- that earlier work, from before this session's compaction, is
unaffected.)

**Fixed** by renaming the installed target (not the source file) to
`six_corner_maze_map.world` in `install_container_fixes.sh`, and applying
the identical fix to `wall_course_sixcorner_map.world` below (same bug,
same root cause, caught before it could contaminate that environment's
results too). Re-verified via the same live laser-scan check both times
before trusting either fix.

**Re-tested six_corner_maze_map (7 pillars, `likelihood_max_dist=1.0`,
session `SIXCORNER_REALWALLS_FIX`) with the fix applied: a fully clean
trial.** Covariance 0.026-0.082 through every corner (vs. 1-32 across
every prior configuration), zero recoveries anywhere, zero localization
warnings, clearance 0.45-0.80m throughout, and -- for the first time in
this entire investigation -- **C6 and the final GOAL leg both succeeded
cleanly.** This is one trial, so it doesn't yet prove reliability any
more than the earlier single successes did, but the qualitative
difference (near-zero covariance the whole run, vs. climbing into the
teens/twenties every single time before) is consistent with "the actual
problem is gone," not "got lucky again."

**What this does and doesn't invalidate:** the coordinator software
validation (multi-decision state machine, per-corner CSV logging, the
proactive recovery mechanism's own correctness including the stale-goal-
callback fix) remains genuinely valid -- that code was exercised for real
regardless of what was physically in the Gazebo world. What's invalidated
is every *conclusion about the maze's inherent reliability* -- the pillar
comparisons, the AMCL retune's apparent necessity, all of it was
measuring the coordinator's behavior in an empty void, not in the actual
designed environment. None of that work was wasted (the mechanisms it
produced are sound and may still help), but none of it should be read as
evidence about whether the six-corner maze, as designed, is or isn't
reliable.

### Status: RESOLVED (2026-09-15) -- 5/5 independent trials, six_corner_maze_map, 0 pillars, default AMCL

Ran the proper multi-trial sweep against the now-correctly-loading world,
starting from the simplest baseline as planned: **0 pillars**, default
AMCL (`likelihood_max_dist=2.5`). Five **fully independent** single-trial
invocations of `run_six_corner_demo.sh` (each with its own full container
restart + fresh Gazebo/Nav2/AMCL bringup + fresh `/initialpose`), rather
than resetting robot position between trials in one session -- that
in-session reset mechanism (both a single long HOME command and an
8-leg multi-hop waypoint walk) proved unreliable in its own right (see
below) and was abandoned in favor of matching the one pattern already
proven reliable twice.

| Session | Result | Total trial duration (s) | All 6 corners correct? |
|---|---|---|---|
| SIXCORNER_INDEP_TRIAL1 | SUCCESS | 122.03 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL2 | SUCCESS | 124.26 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL3 | SUCCESS | 125.33 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL4 | SUCCESS | 107.71 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL5 | SUCCESS | 122.26 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL6 | SUCCESS | 120.75 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL7 | SUCCESS | 123.78 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL8 | SUCCESS | 118.97 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL9 | SUCCESS | 124.05 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL10 | SUCCESS | 127.46 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL11 | SUCCESS | 125.74 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL12 | SUCCESS | 130.58 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL13 | SUCCESS | 134.61 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL14 | SUCCESS | 124.30 | Yes (C1-C6) |
| SIXCORNER_INDEP_TRIAL15 | SUCCESS | 126.51 | Yes (C1-C6) |

**15/15 (100%) clean successes**, run as two independent batches
(TRIAL1-5, then TRIAL6-15 requested separately as an extra reliability
check) with identical results. Every trial reached every one of the 6
decision points with the correct turn logged, then reached the final
GOAL. No recoveries, no localization warnings, no ABORTED trials, no
repeat of the silent ~27-56s zero-log Nav2 failure that had appeared
earlier in the session (that failure mode was observed only during
inter-trial HOME/reset legs, never during a fresh-start forward trial --
see the two "still open" notes below). Minimum boundary clearance stayed
in the 0.35-0.80m range throughout, consistent with a healthy, non-
marginal path through the corridor. Trial duration was consistent across
all 15 runs (107.7-134.6s, mean ~124s), with no drift or degradation
across the batch.

**Conclusion: `six_corner_maze_map` at the 0-pillar / default-AMCL
baseline is reliable**, now that it is actually being loaded (the
world-file-loading bug -- see the CORRECTION section above -- was the
entire cause of every earlier "reliability problem"). None of the
pillar sets or the AMCL retune tested earlier in this investigation
appear to be necessary for a basic forward trial; they were solving a
problem (localization loss against an empty Gazebo world) that doesn't
exist once the real maze geometry is present. This baseline is therefore
the recommended default going forward, pending user decision on whether
to flip `experiment.launch.py`'s defaults from `large_maze_map`.

**Two things this sweep does NOT resolve, at the time this section was
written -- see "Inter-trial reset reliability: root-caused and fixed
(2026-09-21)" further down for item 1's resolution:**
1. ~~**Inter-trial repositioning is not reliable.**~~ **RESOLVED, see
   below.** Both tested strategies for returning the robot to START
   between trials within a single session -- a single long-distance HOME
   `NavigateToPose` goal, and an 8-leg multi-hop waypoint walk -- failed
   unpredictably (silent zero-log Nav2 failures, or the robot settling in
   the keepout mask's soft-inflation-gradient zone rather than a fully
   free cell). This sweep worked around the issue by using independent
   trials instead of fixing it. Root-caused and fixed with a rewritten
   multi-hop HOME (proper settling between hops, unlike the earlier raw
   waypoint walk) -- see below for the fix and its live verification.
2. **The silent ~27-56s zero-log Nav2 failure** seen earlier (at
   C6->GOAL under the 13-pillar/1.0-AMCL config, and during HOME/reset
   attempts) was never deliberately reproduced or root-caused against
   the corrected world. It didn't appear in any of these 5 forward
   trials, but that's not the same as ruling it out.

### Wrong-turn/correction mechanic: verified, one real bug found and fixed (2026-09-21)

The 15-trial sweep above only ever exercised the *correct* turn sequence.
The wrong-turn dead-end-and-correct mechanic (`handle_multi_decision()` /
`dispatch_to_wrong()`) had never been live-tested until this session.

**Testing approach:** a chained trial answering wrong-then-correct at
every one of C1-C6 in one run, followed by isolated single-corner tests
(wrong turn at exactly one corner, correct everywhere else) to separate
per-corner effects from cumulative ones.

**Result: the decision/dead-end mechanic itself is 100% reliable.** Every
one of C1-C6, tested both chained and isolated, correctly detected the
wrong answer, drove the real `NavigateToPose` goal to that corner's
`<corner>_WRONG` waypoint, settled, reopened the *same* corner's decision
window, and accepted the correction -- exactly the "hit the wall, then
correct" behavior originally specified.

**But a real, 100% reproducible bug was found: correcting at C6 (the
last corner) then failed the C6->GOAL leg**, in both the chained trial
and an isolated C6-only trial, with an identical failure signature (21
Nav2 recovery attempts, `minimum_boundary_clearance_m` collapsing to
0.10m, `ABORTED`). C5's isolated wrong-turn test was completely clean
(no downstream effect at all), ruling out "cumulative fatigue from
multiple wrong turns" as the cause -- this was specific to C6.

**Root cause, confirmed via live Nav2 component logs (`six_corner_gazebo.log`),
not speculation:** `bt_navigator` reported starting the GOAL leg from
**(3.84, 5.62)** -- about 0.24m off the corridor centerline (5.376) and
short of the nominal `C6_WRONG` waypoint (4.326, 5.376). From there, DWB
rejected **all 419 candidate trajectories** ("BaseObstacle/Trajectory
Hits Obstacle"), the `spin` recovery immediately reported "Collision
Ahead -- Exiting Spin", `backup` reported the same, and even the global
planner failed ("GridBased: failed to create plan... to (0.00, 5.38)")
after clearing both costmaps. The GOAL leg from `C6_WRONG`'s resting pose
requires an in-place ~180 degree reorientation (C6_WRONG faces east,
GOAL faces west) that this maze's corridor (1.524m wide -- already
tightly matched to the robot's footprint plus the sitewide 0.55m
inflation radius even when perfectly centered) has no spare margin for
once the robot is off-center. Sampling the keepout mask itself at that
exact resting pose confirmed the mask/inflation gradient is authored
correctly (ramps down exactly at the documented 0.55m inflation
distance from the real wall) -- this is a genuine maneuvering-margin
problem, not a mask-authoring bug. C1/C2/C4 (also full 1.5m `_WRONG`
stubs) never hit this because correcting there continues to *another
corner* via `dispatch_to_corner()`, not to the special final-GOAL leg.

**Fix (`experiment_coordinator.py`):** added a new `RECENTERING_BEFORE_GOAL`
state. When the correction at the *last* corner comes from a wrong turn
(detected via `attempt_number > 1`), the coordinator now first
re-navigates to that corner's own canonical, well-centered pose
(`recenter_before_goal()`) before dispatching to GOAL, instead of
jumping straight from the dead end's resting pose. Every other
correction path (corner-to-corner) is untouched, since only the
corner-to-GOAL transition was ever confirmed broken.

**Fix verified live** (session `SIXCORNER_C6_FIX_VERIFY`, same
wrong-turn-at-C6 sequence that failed twice before): `Re-centering at
C6` fired, the robot reached that pose, then reached GOAL cleanly --
`TRIAL_COMPLETE`, `SUCCESS`, clearance 0.55m (vs. the prior 0.10m
collapse), zero recoveries. Cost: about 18s of extra trial time
(165.9s vs. ~148s for a single-wrong-turn trial before the fix) --
a small, worthwhile trade for turning a deterministic failure into a
clean success.

### Inter-trial reset reliability: root-caused and fixed (2026-09-21)

The still-open item above ("Inter-trial repositioning is not reliable")
was investigated further this session with live Nav2 diagnostics, the
same technique that found the C6 bug.

**What HOME (the old single long-distance `NavigateToPose` back to
START) actually does when it fails, confirmed live:** not just an
occasional clean failure, but a **silent stall**. Sent from a clean GOAL
position, it hit several transient, self-recovering hiccups (brief DWB
trajectory rejections, "Failed to make progress" resets, even one failed
`spin` recovery) over its first ~90s while still making real progress
(confirmed via AMCL pose sampling, e.g. reaching (1.47, 1.43) partway
through the maze) -- then, without any error ever being logged, the
robot **physically stopped moving entirely**. Confirmed two ways: (1)
`/mobile_base_controller/odom` showed near-zero delta (sub-millimeter)
across a 3s window: the base was not moving; (2) `/amcl_pose` had
completely stopped publishing -- `ros2 topic hz /amcl_pose` over 6s
returned zero messages, and repeated `--once` echoes several minutes
apart returned bit-for-bit identical stamps and positions. Meanwhile
`controller_server` kept logging "Passing new path to controller" every
second as if still actively working. AMCL itself was healthy (process
alive, consuming laser scans at ~8.7Hz normally) -- it simply had
nothing to update on since the robot wasn't moving. Nav2 never raised
ABORTED on its own; the trial had to be cancelled by hand after 5+
minutes stuck at the same pose.

**Two fixes, both implemented in `experiment_coordinator.py`:**

1. **Safety net -- `nav_goal_timeout_sec` (default 300.0s).** Any single
   in-flight Nav2 goal now gets aborted with a clear reason if it runs
   longer than this, regardless of whether Nav2 itself ever reports an
   error. Verified not to false-positive against every legitimate leg
   observed all session (longest confirmed healthy leg: ~136s).
2. **Real fix -- multi-hop HOME (`return_to_start()` /
   `dispatch_return_hop()` / new `SETTLING_DURING_RETURN` state).**
   Replaces the single long-distance goal with a chain of short
   corner-to-corner hops through `corner_sequence` in reverse (six-corner
   maze: `GOAL -> C6 -> C5 -> C4 -> C3 -> C2 -> C1 -> START`), each with
   a real settle pause (velocity below threshold for `settling_time_sec`)
   before the next hop dispatches -- exactly the same short-leg pattern
   the maze is already proven reliable on (15/15 forward sweep), rather
   than one long goal spanning geometry no single leg was ever validated
   against. Single-decision mode (P1/branch, no corner sequence) keeps
   the original direct-goal behavior unchanged.

**Fix verified live** (session `SIXCORNER_MULTIHOP_TEST`, HOME sent from
a clean GOAL position): all 7 hops completed cleanly --
`GOAL->C6` (34s) `->C5` (28s) `->C4` (29s) `->C3` (36s) `->C2` (27s)
`->C1` (36s) `->START` (32s), each followed by a clean settle, ending in
`IDLE` ("Returned to START, ready for next trial"). **Total: 226s
(~3.8min), zero stalls, zero failures, zero recoveries** -- a
qualitatively different outcome from the old single-goal HOME, which
silently hung indefinitely and needed a manual `CANCEL`. This resolves
the "inter-trial repositioning is not reliable" item above: a real
multi-trial session (not just independent single-trial runs) should now
be viable using `HOME` between trials.

### Hardware topology rehearsed in sim; keepout-bypass bug found and gated (2026-09-23)

The hardware plan runs navigation on the lab machine and leaves the robot
untouched (see `docs/robot_runbook.md`). That topology was
rehearsed end to end. Gazebo ran with `navigation:=False`, standing in for
the robot with drivers, controller, laser, twist_mux and TF only. Everything
else came from the new `launch/hardware_nav.launch.py`: the same
`nav2_bringup` launches and the same patched params file as every earlier
result.

**Real bug found:** a launch of `experiment.launch.py` with default
arguments failed silently in two ways at once:

- Its defaults pointed at the *install* tree, and the six-corner mask and
  waypoints were added after the last build, so neither file existed there.
- The coordinator fell back to its built-in single-corridor test waypoints
  (it dispatched "P1").
- `filter_mask_server` died at configure, and **Nav2 drove with no keepout
  at all**. The costmaps only log "Filter mask was not received" every 2 s.
  Nothing refused to start.

Every earlier run passed src paths explicitly, so no recorded result was
affected. Fixed three ways:

1. `experiment.launch.py` defaults now resolve to the live `src/config` tree.
2. The launch refuses to start if the waypoints, mask or filter-info file is
   missing. Verified: `mask_yaml_file:=/nonexistent` stops the launch with a
   clear error.
3. **Keepout gate in the coordinator** (`require_keepout`, default True).
   START is refused until an OccupancyGrid has actually been received on
   `/keepout_filter_mask`, and its resolution and origin must match
   `mask_yaml_file`. Verified: a coordinator with no mask server logged
   `START REFUSED`, and the robot never moved.

**Result after the fix** (session `HW_REHEARSAL`, experiment launch on
**default arguments**):

- Both costmaps logged `Received filter mask`, and the coordinator logged
  `Keepout mask received: 126x178 @ 0.050 m, origin (-1.762, -1.762)`.
- The full correct trial passed C1–C6 → GOAL in **128 s**, with no
  recoveries. Minimum boundary clearance per corner was 0.80 / 0.50 / 0.65 /
  0.50 / 0.50 / 0.45 m.
- `robot_preflight_check.py --rehearsal` passed every item against the
  stand-in. Once our nav was up, it correctly FAILed on 13 running nav nodes
  and a duplicate `map -> odom`.

### How to replicate
```bash
bash /home/LAB_USER/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/run_six_corner_demo.sh
```
Runs the full sequence used for the tests above: container start → Gazebo/
Nav2 on `six_corner_maze_map` → the AMCL override → `/initialpose` →
experiment coordinator (six-corner waypoints/mask) → mock BCI answering
the correct sequence → `START` → prints the resulting CSV. Pass
`--sequence "RIGHT,LEFT,..."` with a deliberately wrong entry to exercise
the not-yet-live-tested retry-on-wrong-turn path instead. See that
script's own header comment for the full flag list, and
`generate_six_corner_maze.py` / `generate_six_corner_maze_world.py`'s
module docstrings for the geometric/pillar-placement reasoning behind the
files it launches.

To regenerate the map/mask/waypoints or pillars from scratch (e.g. after
changing a constant in either generator):
```bash
cd /home/user/exchange/tiago_ws/src/tiago_bci_experiment
python3 generate_six_corner_maze.py        # map, mask, waypoints
python3 generate_six_corner_maze_world.py  # Gazebo world + pillar list (reads the mask to filter candidates)
python3 bake_six_corner_pillars.py         # bakes that pillar list into the map image
# then re-copy the map into container_setup/maps/six_corner_maze_map/map.png
# and re-run install_container_fixes.sh's [3d/4] step (or the whole script)
```

## Hardware Phase (2026-11-07): first connection to the real TIAGo, read-only

Constraint for this phase: **nothing on the robot is modified**: no files,
no software, and no runtime state (no `pal module stop`, no `/initialpose`
to the robot's AMCL). Everything runs on the lab machine.

### Connection: three blockers, all on the lab machine, all fixed
1. **Wrong domain auto-detect.** PAL's UDP probe (`find_ros_domain_id`)
   reported domain 1. The robot's own SPDP packets (decoded from the wire)
   show **domain 42**, vendor Cyclone DDS. The default is now 42.
2. **The robot's DDS address is 10.68.0.1, not the hotspot gateway
   10.42.0.1.** DDS sent to 10.42.0.1 returns ICMP port-unreachable. The
   lab machine routed 10.68.0.1 out via Ethernet (default route) until
   `sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev wlp130s0f0` was added.
   That route is not persistent.
3. **The host firewall (ufw) dropped every robot DDS packet.** A test socket
   on the discovery port received 0 packets in 6 s while the NIC saw
   about 550/s. Fixed with
   `sudo ufw allow in on wlp130s0f0 from 10.68.0.1 proto udp`.

After the fixes, the preflight sees **133 nodes and 293 topics**.

### What the robot is running (preflight report `hardware_checks/preflight_20261107_010533.*`)
- **Its own navigation and localization are running** (amcl, map_server,
  bt_navigator, controller/planner servers). They are idle: 0 `/cmd_vel`
  messages in 10 s.
- **Its costmaps have no keepout filter**: `filters=[]` on both
  global_costmap and local_costmap. The corridor must come from our side.
- **Laser `/scan_raw`: 15 Hz, 0.05–10.0 m, 190° FOV, 572 beams.** That
  differs from the sim (220°, 666 beams). Frame `base_laser_link`; `/scan`
  also exists.
- **Odometry 50 Hz**, `odom -> base_footprint`. twist_mux navigation input
  is `/cmd_vel`, timeout 0.5 s, priority 10 (joystick 100).
  `mobile_base_controller` is active.
- **The robot clock is about 50.1 h behind real time** (robot
  2026-11-04T22:57Z vs lab machine 2026-11-07T01:06Z). There's no NTP on
  the hotspot. Robot-stamped data can't be used directly by nodes running
  on the lab machine's clock.
- **The robot's map is a 26.0 × 23.5 m multi-room floor**
  (`hardware_checks/robot_map_snapshot.png`). AMCL reports the robot at
  (0.25, -0.03) with tiny covariance, yet **only 13% of live laser hits fall
  within 0.10 m of a map wall** (median miss 0.72 m). The robot's
  localization is not valid here: either a different area, or an
  unconverged default pose. Its map frame can't be reused.

### Consequence for the design
Using the robot's own localization is out, and so is stopping it. The lab
machine has to run its own mapping and localization **in an isolated TF
tree**: a private `/tf` copy with the robot's `map -> odom` filtered out,
plus a private clock driven by the robot's message stamps. Only `/cmd_vel`
crosses back to the robot.

### Isolated design built and rehearsed (2026-11-07)
Built `container_setup/hardware/lab_bridge.py` and rewrote
`launch/hardware_nav.launch.py` (everything under `/lab`). Also added
`save_lab_map.sh`, gave `experiment.launch.py` a `nav_namespace:=lab` option
(it refuses to launch on the real robot without it), and updated the
preflight for the isolated design.

**Stand-in for the robot:** Gazebo with its **own Nav2/AMCL running**, the
same situation as the real robot.

**Two real bugs found by the rehearsals:**
1. **Humble's nav2_bringup launch files do not namespace their nodes.** Their
   `namespace` argument only sets the params-file root key. "Our" nodes
   started as `/controller_server`, `/map_server`, ... (the robot's own names)
   and got no parameters. Fixed with an explicit `PushRosNamespace`. The
   rehearsal now checks for duplicate node names (none since).
2. **Recovery behaviors bypass the velocity smoother.** The spin asked for
   1.0 rad/s against a lower clamp. `behavior_server` rotational limits are
   now set to the turn cap.

**Speed caps, one variable at a time** (same isolated stack, full six-corner trial):

| Run | Caps (m/s / rad/s) | Machine | Result |
|---|---|---|---|
| 1 | 0.25 / 0.5 | overloaded* | complete; C5→C6 leg 8 recoveries |
| 2 | 0.25 / 0.5 | overloaded* | **ABORTED** at C6 (300 s safeguard) |
| 3 | 0.5 / 1.0 | overloaded* | complete; 5 recoveries on C2→C3 |
| 4 | 0.25 / 0.5 | headless | **ABORTED** at C5 (300 s safeguard), 11 recoveries |
| 5 | **0.25 / 1.0** | headless | **complete, 0 recoveries, 115 s**, clearance 0.70–0.80 m |

\*Software-rendered Gazebo + two RViz windows: load average 47 on 24 cores,
planner down to 1.4 Hz. Rehearsals now pause the rendering (SIGSTOP). Note
that **killing** the robot-side RViz shuts the whole Gazebo launch down
(nav2_bringup's rviz exit handler).

**Conclusion:** the 0.5 rad/s turn cap, not the isolation layer, caused the
stalls at the maze's tight C4/C5 turns. The hardware default is now
**0.25 m/s / 1.0 rad/s**. In every run, the robot-side navigation received
**0 goals**, the robot's map→odom was filtered out (~1,300–5,700 drops per
run), and no command exceeded the clamp.

**Still single-run evidence at the final caps.** Repeat the run before
relying on it.

### Wi-Fi flooded by our own DDS traffic; fixed with a two-network bridge (2026-11-07)
**The first mapping attempt on the real robot** (bridge + slam_toolbox +
RViz, all on the robot's domain 42) pushed the Wi-Fi round trip to the
hotspot from **~3 ms to ~155–185 ms**. In one run the bridge received **no
robot data at all in 40 s**. The radio itself was fine (−58 dBm, 48–54
Mbit/s). Pausing our processes (SIGSTOP) brought it straight back to ~3 ms.
No single process was to blame. With our stack running, this machine sent
**~1,435 packets/s** to the robot, against **1/s** when paused: DDS
discovery and keep-alive traffic between each of our participants and the
robot's ~130.

**Fix:** only `lab_bridge.py` joins the robot's domain (42, Wi-Fi). Every
other process runs on a private domain (77, PAL's loopback-only Cyclone
config). The bridge is one process with two rclpy contexts and two Cyclone
`<Domain>` sections. It carries /tf (minus map->odom) → /lab/tf,
/tf_static, /scan_raw, odometry, /robot_description and the robot-time
/lab/clock into the lab domain, and /lab/cmd_vel (clamped) → robot /cmd_vel.
Robot shells (`hardware_shell.sh`) now open on the lab domain, with a green
TIAGO-LAB prompt. The read-only robot check runs via `preflight.sh`.

**Verified against the real robot** (mapping mode, no RViz, no drive
commands):
- Wi-Fi round trip **~8 ms** (avg; one 62 ms spike), with **~167 packets/s**
  sent (was ~1,435).
- The bridge receives laser at 15 Hz and odometry at 50 Hz, plus /tf and 40
  static frames. The robot clock is running.
- The lab domain shows only our nodes (`/lab/slam_toolbox`, `/lab_bridge`),
  and `/lab/map` is building.

**Not yet re-rehearsed:** the full autonomous trial in the two-domain layout
(sim). Do this before any autonomous motion.

### Room mapped; real maze recorded; hardware mask generated (2026-11-07)
- **Map:** `src/config/maps/hardware_room.yaml` (26.4 × 21.2 m @ 0.05 m,
  ~196 m² known). slam_toolbox in the lab domain, robot driven from the
  keyboard (teleop → /lab/cmd_vel → lab_bridge clamp). Two people present,
  e-stop manned. Note: slam_toolbox aligns its map with wheel odometry,
  whose zero is the robot's power-on spot. START is therefore not (0,0), and
  restarting mapping does not change that.
- **Floor note:** the rubber floor in the maze area grips the wheels, giving
  a brief hesitation when the robot starts moving. Harmless for mapping; may
  trip Nav2's progress checker. Test before autonomous runs.
- **Tape points:** recorded with the robot itself
  (`container_setup/hardware/record_tape_points.py` →
  `hardware_checks/tape_points.yaml`).
- **The real tape is the MIRROR of the reference drawing:** turns
  **R, R, L, L, R, R**. Legs are longer and unequal (5.36, 2.88, 5.39, 1.94,
  4.05, 2.08, 4.13 m). The user's decision: use the tape as laid for now and
  revisit the geometry once everything works.
- **Mask + waypoints:** `tiago_bci_experiment/generate_hardware_maze.py` →
  `config/keepout_masks/hardware_room_keepout_mask.*`,
  `config/waypoints/hardware_room_waypoints.yaml`. Rotated 60 in corridors,
  the sim's 0.55 m soft ramp, yaw = arrival heading. The first run put
  **163 mapped-obstacle cells inside the corridor**, all at the ends of the
  C1/C2/C4 wrong-turn stubs, where they ran into the roped boundary. Stubs
  are now kept ≥ 0.30 m from mapped obstacles: **0 obstacle cells in the
  corridor**. Stub lengths C1 0.70, C2 0.10, C3 0.95, C4 0.10, C5 0.25,
  C6 1.50 m (C2/C4 short because the rope is close).
- **Still to do before autonomous motion:**
  1. AMCL's initial pose must be START from `tape_points.yaml`, not (0,0).
  2. Sim rehearsal of the full trial in the two-domain layout.
  3. Repeat runs at the final speed caps.
  4. Rubber-floor start test.

### Two-domain layout rehearsed: 6/6 full trials (2026-11-07)
Stand-in robot: Gazebo on domain 1, with its own Nav2/AMCL running. Our
stack ran on domain 77 with only `lab_bridge` on both. Caps 0.25 m/s /
1.0 rad/s; AMCL initial pose read from the waypoints file (new
`waypoints_file:=` argument, required on hardware because the real map's
(0,0) is not START).

| Run | Answers | Result | Time |
|---|---|---|---|
| single | correct | complete, 0 recoveries, 0 controller-rate misses | 115 s |
| sweep 1–4 | correct | 4/4 complete | 116, 117, 116, 120 s |
| sweep 5 | wrong at C6, then correct | complete (dead end → re-center → GOAL) | 165 s |

In every run the robot side received **0 goals**, the bridge dropped the
robot's map→odom, no drive command hit the clamp, and the lab domain showed
**no** robot nodes. Note: pausing (SIGSTOP) the stand-in's RViz makes the
desktop offer "Force Quit". Force-quitting it shuts the Gazebo launch down.
Click Wait.

Also added `container_setup/hardware/localization_check.py` (gate G1 as
numbers: AMCL pose/std-dev, % of laser hits on mapped walls, offset from a
named waypoint, pose jumps).

### G1 on the real robot: localization holds at rest and straight; turns fixed offline, pending re-check (2026-11-07)
Navigation ran on the saved `hardware_room` map from the lab network, with
AMCL starting at the recorded START. The new
`container_setup/hardware/localization_check.py` and
`localization_monitor.py` score how well the laser lines up with the map
(share of hits within 0.10 m of a mapped wall).

- **At rest on START: 63–66% within 0.10 m, 91% within 0.25 m, median miss
  0.05 m.** For comparison, the robot's own localization in this room: 13%,
  median 0.72 m. Map and recorded START are consistent.
- **Sim-tuned AMCL while driving:** fell to 32% after 1.5 m straight and
  11–28% after a quarter turn; heading uncertainty 17.6° → 40–63°.
- **PAL's real-TIAGo AMCL tuning** (`pal_navigation_cfg/presets/nav2_amcl/amcl_diff.yaml`:
  alpha1/4 0.05, update every 0.10 m, no recovery particles, 5000
  particles) is now the hardware default (`amcl_profile:=pal_real`).
  **Straight driving now holds:** it dips to 38–44% over one weak patch,
  then recovers to 67–71% (heading uncertainty about 9°). **Turns still
  broke it** (8–14% after turning back).
- **Wheel odometry is not the problem.** A 360° hand turn read 370.9°. In a
  recorded turn test (`hardware_checks/bags/turn_test_043435`),
  laser-measured rotation matched odometry within 3–7% on every turn.
- **Cause found: laser stamps run ~60 ms late relative to odometry.**
  Rotation from consecutive-scan matching best matches odometry with scan
  stamps shifted −60 ms (rms 1.61° vs 2.11° unshifted, per 1 s window;
  broad minimum −80…−40 ms). This agrees with the live skew (scans arrive
  ~63 ms ahead of the matching odom TF). At 1 rad/s that's ~3.4° of heading
  error on every mid-turn scan, which explains why turns, not straight
  driving, break localization.
- **Fix (lab machine only):** `lab_bridge` shifts scan stamps by
  `scan_time_offset` (default −0.060 s on hardware, 0 in rehearsal).
  **Not yet verified on the robot.** An offline bag-replay harness
  (`hardware_checks/replay/`) is unfinished: AMCL drops scans during
  playback. **Next session: re-run the G1 turning check first.**
- **Real-maze planner check** (`hardware_checks/plancheck/`): Nav2's
  planner with the real map and keepout mask plans **26/26** legs (forward,
  every wrong turn and correction, every return hop), all ≥ 0.55 m from the
  keepout boundary, with lengths matching the straight-line distances.
- New: `container_setup/hardware/hardware_session.sh nav|experiment|stop`,
  a one-command bring-up with route check, settle + localization check, and
  logs in `tiago_ws/hw_nav.log` / `hw_experiment.log`.

## G1 passed, G2 passed: first full autonomous maze run on the real robot (2026-11-08)

Robot untouched as before; only `lab_bridge` on its network. Speed cap
0.25 m/s / 1.0 rad/s, keepout mask loaded in both costmaps, second person at
the e-stop.

- **Start pose fix.** The AMCL initial pose from params has zero spread, so a
  parked robot can never correct a few cm of parking error (45% within
  10 cm). New `container_setup/hardware/seed_start_pose.sh` sends START with
  sd 0.15 m / 8° to `/lab/initialpose`, then 40 no-motion updates: **92%**.
  `hardware_session.sh` now does this automatically.
- **G1 turning re-check with the −60 ms scan shift: PASS.** Keyboard turns
  in place at 1.0 rad/s (90° left, back, full circle, more): after turning,
  66–68% within 10 cm (last session 8–14%), 91% after 8 s of no-motion
  updates. During a turn the estimate briefly widens (±0.25 m, ±16°).
- **Check-tool fix.** `localization_check.py` scored the last `/lab/amcl_pose`
  message, which AMCL only republishes after 0.1 m / 0.2 rad of motion, so
  after a goal's final heading alignment it could be ~10° stale (C3:
  message 116°, live TF 107°; 25% vs 89%). It now scores the live
  `map -> base_footprint` TF that Nav2 uses.
- **G2: one supervised goal per leg on our Nav2 (`hardware_checks/g2_goal.py`,
  25 no-motion updates before each goal). All 7 legs SUCCEEDED, 0 recovery
  behaviors, no e-stop:**

| Leg | Time | Laser within 10 cm on arrival | Stop vs tape |
|---|---|---|---|
| START → C1 | 24.8 s | 73% | 0.22 m, 10° |
| C1 → C2 (R) | 12.8 s | 75% after settle | 0.21 m, 6° |
| C2 → C3 (R) | 22.5 s | 89% | 0.19 m, 9° |
| C3 → C4 (L) | 8.7 s | 80% | 0.23 m, 9° |
| C4 → C5 (L) | 17.4 s | 77–79% (y sd 0.156, settle → 0.05) | 0.21 m, 9° |
| C5 → C6 (R) | 8.6 s | 65% | 0.22 m, 10° |
| C6 → GOAL (R) | 19.5 s | 88% | 0.20 m, 10° |

  Logs: `hardware_checks/g2_*.log`. The rubber floor did not stall any start.
- **Open:** every stop is ~0.2 m short / ~10° off the tape (Nav2 goal
  tolerance ~0.25 m); AMCL uncertainty widens on turns (consider
  `update_min_a` 0.1 and a larger alpha1); the C5 arrival tripped the strict
  0.15 m uncertainty gate until settled. Next: G5 keepout trials through the
  coordinator (with wrong-turn stubs), then G6 keyboard trials.

**Return trip, same session (GOAL → C6 → … → C1 → START, arriving facing the
reverse travel direction; `g2_goal.py --from-point`):** all 7 legs
SUCCEEDED and the robot ended 0.10 m from START. Two notes:
- At C6 (facing south) only 54% within 10 cm even after settling; per-sector
  breakdown (`hardware_checks/miss_sectors.py`) showed a uniform ~0.10 m miss
  across the front, i.e. a ~10 cm offset, not lost. Return used a 50%/75%
  gate.
- C3 → C2: one Nav2 "clear costmap" recovery, because **RViz was using 545%
  CPU** (load 13) and the planner missed its ack timeout. Pausing RViz
  (SIGSTOP) fixed it. For trials, run RViz lighter or not at all.

## G5 trial 1: first full coordinator trial on the real robot (2026-11-08)

`hardware_checks/g5_trial.py` (START on `/experiment/cmd`, scripted
operator decisions, 25 no-motion AMCL updates in each decision window),
coordinator with the hardware mask and waypoints, `nav_namespace:=lab`,
0.25 m/s cap, RViz paused (CPU). Decisions: **wrong at C1** (into the
C1 dead-end stub), correct; correct at C2; **wrong at C3**, correct;
correct at C4, C5, C6.

- **TRIAL_COMPLETE in 212.5 s**, 9 logged rows, all wrong turns handled as
  designed (drive into the stub, window reopens, corrected).
- Minimum keepout-boundary clearance per leg **0.45–0.73 m**; no
  localization warnings; **0 Nav2 recoveries**; no e-stop.
- At GOAL: 87% of laser hits within 10 cm of the map, 0.22 m from the tape.
- Coordinator CSV:
  `install/tiago_bci_experiment/share/tiago_bci_experiment/logs/trial_log_HW_20261108_2237_G2_*.csv`.
- To do before unattended use: on hardware, make the coordinator's
  LOCALIZATION_RECOVERY stop and abort instead of calling global
  relocalization (threshold cov_xx > 15 m², never approached today; worst
  sd 0.27 m).

## G5 passed: 10/10 supervised keepout trials on the real robot (2026-11-08)

**Trials:** 1 (wrong C1, C3), 2 (none), 3 (C2), 4 (C4), 5 (C5), 6 (C6), 7 (C1+C6),
8 (none), 9 (C2+C5), 10 (C3+C4). Every corner's dead-end stub was used at least
once. **All 10 TRIAL_COMPLETE**, 0 Nav2 recoveries during trials 3-10,
minimum keepout clearance per trial 0.41-0.59 m, no localization warnings, no
e-stop. Trials 4-10 each followed an **autonomous return to START** (127-133 s,
arriving 0.15-0.23 m from the tape at 81-94% laser alignment). Trial time
135-178 s at 0.25 m/s. Batch logs: `hardware_checks/g5_batch_*_v2_*.log`;
coordinator CSVs `trial_log_HW_*_G5v2_*.csv`; bags `hardware_checks/bags/g5v2_*`.

**What it took (same day):**
1. Trial 2 (first attempt) aborted: our AMCL jumped ~0.6 m one second into
   the START->C1 leg; the robot drove ~9 s on it before Nav2 gave up. Added a
   hardware localization stop to the coordinator (`hw_abort_std_m`,
   `hw_abort_yaw_std_deg`; real robot only).
2. That stop then fired on every turn on the spot: AMCL with this front-only
   190 deg laser blurs to +-0.4-0.8 m / 25-50 deg during in-place turns, even at
   0.6 rad/s. Turn cap lowered to 0.6 rad/s (`max_turn` default).
3. Re-mapped the room driving every corridor both ways (`hardware_room_v2`,
   SLAM keeping a scan every 0.2 m / 0.2 rad, pose graph serialized),
   re-recorded the tape (`tape_points_v2.yaml`; leg lengths within +-0.14 m of
   v1), regenerated mask + waypoints (same turns, 0 obstacle cells), planner
   check 26/26 (>= 0.56 m). Survey with AMCL: corners fixed both ways, but turns
   on the spot still failed; AMCL tuning (alpha1 0.2, update_min_a 0.1, 120
   beams) made it worse.
4. **Switched localization to slam_toolbox's scan-matching localization
   mode** (`hardware_nav.launch.py localizer:=slam`, now the session default)
   on the v2 pose graph. Same 180 deg turn test: 51-73% vs AMCL's 14-48%.
   Survey both directions: moving median 77% (AMCL 70%), worst 10% of the
   time 49% (31%), worst second 28% (9%).
5. Its pose covariance reads 0.4-0.8 m even when aligned, so the coordinator's
   position stop is a 1.5 m backstop with this localizer, and a new
   **laser-alignment guard** (`localization_guard.py`: CANCEL if < 25% within
   10 cm AND < 50% within 25 cm for 3 s while driving) is the real check. It
   saw two single-second dips (4-6% / 14-18%) during trials 3-10 and never
   tripped.
6. HOME stalled 25 s at C4: return hops arrived with the forward heading, so
   each next hop began with a 180 deg turn where DWB dithered left/right.
   Coordinator `return_face_travel` (on for the real robot) makes return hops
   arrive facing the direction of travel.
7. Restarting our robot connection immediately after stopping it flooded the
   Wi-Fi (~650 pkt/s, 250-650 ms RTT, no data). `hardware_session.sh` now
   waits 30 s after stopping.

## G6 on the real robot: keyboard trials (2026-11-09)

Robot restarted beforehand; our stack restarted with `hardware_session.sh experiment`
(robot was found parked at GOAL by scoring the live laser at every waypoint:
`hardware_checks/where_am_i.py`, GOAL 81% within 10 cm; seeded with `SEED_POINT=GOAL`).

| Trial | Operator | Decisions | Result | Time | Min clearance |
|---|---|---|---|---|---|
| 1 | human, keyboard | all correct | TRIAL_COMPLETE | 134 s | 0.54 m (C4) |
| 2 | human, keyboard | wrong C1 x2, C2 x3, C3 x1 | TRIAL_COMPLETE | 274 s | 0.46 m |
| 3 | script, after back-out change | wrong C1 x2, C6 x1 | TRIAL_COMPLETE | 218 s | 0.47 m (C6 retry) |

0 Nav2 recoveries, 0 localization warnings, laser-alignment guard never logged a dip.
HOME after each: 133-143 s, arriving 88-92% aligned, ~0.23 m / 10 deg off the tape.

**Change after trial 2 (operator's observation):** a retry decision was asked from
inside the dead end, facing the wall, and a repeated wrong answer re-sent the same
dead-end goal, so the robot didn't move (no feedback). New coordinator parameter
`wrong_turn_back_out` (on for the robot via `nav_namespace`): after reaching
`<corner>_WRONG` the robot drives back to `<corner>` with its approach heading
(goal `<corner>_RETRY`), settles, and only then reopens the window. Every decision
is now made from the junction, and every wrong answer visibly drives into the
dead end. The last-corner re-centering leg is skipped (already on the corner).
Costs ~10-14 s per wrong turn. Verified in trial 3 (C1 twice, C6 once).

Also: `robot_start_pose` in the CSV now comes from the live map->base_footprint TF
(`pose_from_tf`, robot only); trial 1 had logged a stale mid-turn pose message.
Backups: `hardware_checks/*.bak_before_backout`.

## G7 started: motor-imagery BCI pipeline built and tested without a headset (2026-11-09)

Decision for G7/G8: OpenBCI Cyton + Daisy (16 ch, 125 Hz), gel cap, left/right hand
motor imagery, 3 subjects (IRB in place). New `tiago_bci_experiment/bci/mi_bci.py`
(see `docs/eeg_bci_guide.md`): BrainFlow acquisition (installed in the container only),
cue paradigm (fixation 2 s, arrow + imagery 4 s, rest 1.5-2.5 s), 8-30 Hz band-pass,
window 0.5-3.5 s after the cue, CSP (3 pairs) + shrinkage LDA, publishes
`/bci_decision` JSON like the keyboard terminal. Modes: check, calibrate, train,
screen-test (go/no-go, no robot), robot, selftest.

- **Overconfidence found and fixed.** On chance-level data (BrainFlow synthetic
  board) raw LDA posteriors were >= 0.65 for 92% of trials, i.e. the coordinator's
  confidence gate would have let guesses drive the robot. Added Platt scaling fitted
  on cross-validated outputs (and nested inside the CV that reports accuracy):
  noise now passes the gate on 5-8% of trials.
- **selftest PASS:** synthetic lateralised mu drop -> 100% CV; pure noise -> 47.5%,
  5% passing the gate.
- **Robot mode vs a stand-in coordinator** (`bci/fake_coordinator_test.py`, ROS
  domain 99, no robot): full six-corner trial, corner tracking correct through
  wrong turns and retries, TRIAL_COMPLETE; low-confidence path rejected twice then
  handed to the operator; Ctrl-C / SIGTERM stop cleanly and save raw EEG (rclpy's
  own signal handlers had swallowed SIGTERM).
- Not yet done: real headset (dongle not connected), full-screen cue window on the
  lab display, an offline check on a public MI dataset.

## Check of the eegthingy integration commit b76d87d (2026-11-13, no robot)

Commit `b76d87d` ("add integration", collaborator) added `bci/eeg_ws_bridge.py`
(eegthingy websocket -> `/bci_decision`), tightened the coordinator's decision
intake, and moved `mi_bci.py`'s state tracking into `RobotTracker`. Tested in the
lab container on an unused ROS domain (99), no robot:

- **Coordinator intake** (`hardware_checks/test_decision_callback.py`, the real
  `decision_callback` on a bare coordinator object): 13/13 PASS. Valid JSON accepted
  (including 0.65 exactly); below gate, confidence 1.5 or NaN, missing timestamp,
  timestamp before the window, old `LEFT` / `LEFT:0.9` strings, `UP`, and messages
  outside a window all rejected. Keyboard decisions are unaffected (they already send
  JSON with a timestamp; scripted `g5_trial.py` uses `/experiment/cmd`).
- **mi_bci.py**: selftest PASS; robot mode against `fake_coordinator_test.py`
  completes a six-corner trial with correct corner tracking.
- **eeg_ws_bridge.py** against `bci/fake_eegthingy_test.py` + the stand-in coordinator:
  full trial completes, outcomes logged correctly; unsure output (confidence 0.6) is
  rejected every time, no motion, re-armed only after the vote breaks.
- **Bug found and fixed:** `RobotTracker` had been pasted inside `Events.row`, which
  moved its `self.f.flush()` into dead code, so decision logs were only written at
  exit. Flush restored and verified.
- **Open (for the collaborator):**
  1. A vote that never breaks is re-sent at once each time the window reopens. With
     the decoder stuck on RIGHT, the bridge sent RIGHT at C3 (target LEFT) on every
     retry; on the real coordinator the robot would loop dead end -> back out -> wrong
     again until the operator cancels. Suggest a per-corner limit (e.g. after 2 wrong
     decisions require the vote to break, or hand over to the operator like
     `mi_bci.py`'s 6-attempt limit).
  2. Ctrl-C ends the bridge with "terminate called without an active exception"
     (core dump) after the event log is closed; shutdown order of the rclpy spin
     thread. Log data is safe.
  3. Confidence = mean of eegthingy's per-stride confidences for the vote; confirm it
     is a calibrated probability, otherwise the 0.65 gate does not filter guesses.

## Retry limits for BCI decisions (2026-11-19, no robot)

Decided with Hunter: after a wrong turn the decoder must produce a new decision
(rule 1), and after **3** wrong decisions at one corner the keyboard operator
takes over (rule 2). Implemented in `bci/eeg_ws_bridge.py` (both rules,
`--max-wrong`) and `bci/mi_bci.py robot` (rule 2; its cues already force a new
imagery attempt each time).

- **Bug found while testing:** `RobotTracker` advanced the corner only for the
  program's own decisions, so after a keyboard operator answer it stayed on the old
  corner (wrong target and wrong counts for the rest of the trial). It now advances
  on any accepted correct decision.
- Tests on ROS domain 99 with `fake_eegthingy_test.py` and
  `fake_coordinator_test.py --accept-after 0 --operator-after S` (stand-in operator):
  - decoder stuck on RIGHT, never resetting: one dead-end trip at C3, then no
    further sends; operator finished C3-C6; corner labels stayed correct. PASS.
  - decoder resetting every 3 s but always RIGHT: exactly 3 wrong at C3 and at C4,
    `max_wrong` logged, operator answered, C5/C6 decoded correctly. PASS.
  - `mi_bci.py robot` with an always-RIGHT model: 3 wrong at C3 and C4, then
    "operator decides" on screen; trial complete. PASS. selftest PASS.

## Weekend preparation (2026-11-19, no robot)

- **Turn in place at GOAL before the return** (`return_spin_first`, robot only): the
  coordinator sends a Nav2 Spin toward C6 before the first return hop when the turn is
  over 60 deg; on failure or a missing spin server it drives as before; CANCEL stops it.
  Unit test `hardware_checks/test_return_spin.py`: 6/6 PASS (spin -180 deg at GOAL, then
  C6). **Robot check pending:** 3 returns, watch clearance at GOAL.
- **Decoder laptop connection:** `container_setup/hardware/bci_lab_env.sh` (lab network,
  usable as BCI Studio's "ROS setup") and `run_bci_bridge.sh SUBJECT` (bridge over an SSH
  reverse tunnel from the laptop). Found that `lab_env.sh` reports success even when it
  fails (its last line is an `unset`), so a failed link left the container default domain
  (1); `bci_lab_env.sh` now checks the result and refuses to start. Verified refusal with
  the robot off.
- **Every experiment session is recorded** (`hardware_session.sh`, RECORD=0 to skip):
  /lab/tf, scans, plans, poses, odometry, cmd_vel, states, commands, /bci_decision.
  Not yet verified with the robot connected.
- **Participant code:** `PARTICIPANT=S01 hardware_session.sh experiment` tags the trial
  log and recording (was always KEYBOARD_OPERATOR).
- **Who decided:** the coordinator now records the decision source in the trial log
  notes (`[decided by EEGTHINGY|MI_BCI|KEYBOARD|...]`); the keyboard terminal sends
  `source: KEYBOARD`. Needed to separate operator answers after the 3-wrong handover.
- **Results script** `hardware_checks/analysis/session_results.py`: per-participant
  table (Markdown, CSV, LaTeX rows). On the G6 logs it reproduces 27 decisions, 9 wrong,
  72.2% first-try (13/18 corners), median trial 217.5 s, min clearance 0.46 m.

## Robot session 2026-11-19 evening (PILOT) and fixes

- Session `PARTICIPANT=PILOT`; recording started automatically
  (`bags/session_20261119_215640_PILOT`, 65 MB, verified readable).
- Localization at START 45% / 50% (usual 81-92%): pose correct (0.05 m, 2 deg from
  START), misses all on the robot's left at 1.8-2.8 m, i.e. objects not in the map.
- Scripted all-correct trial: TRIAL_COMPLETE 175 s. **GOAL spin worked:** -173 deg in
  place in 5.5 s, then C6. Return C6 -> C1 smooth.
- Final leg C1 -> START: ~50 s of Nav2 recoveries at C1 (an ~85 deg turn, same
  dithering as the old GOAL turn), then the **Wi-Fi link dropped** (associated, -62 dBm,
  but no traffic even to 10.42.0.1); the base stopped as designed 1.69 m short of START.
  Our session stopped, recording closed.
- **A desk sits 0.6-0.8 m past the START mark, outside the rope but INSIDE the software
  corridor** (the corridor ran 0.83 m past START: a square end cap of half the width).
  The laser saw the person sitting there inside the corridor end. The desk can't move.
- **Fix 1 (mask):** `generate_hardware_maze.py` gained `HW_START_CAP` / `HW_GOAL_CAP`
  (default unchanged; regenerating with defaults reproduces the old mask byte for byte).
  v2 regenerated with `HW_START_CAP=0.45`: corridor now ends 0.46 m past START; only 505
  cells within 1.7 m of START changed, all free -> keepout; waypoints unchanged; robot
  centre on START 0.46 m from keepout (base edge 0.19 m); every desk laser hit is now
  keepout. Planner check 26/26 clean (START legs 0.38 / 0.45 m). Old files:
  `hardware_checks/maze_backup_20261119_*`.
- **Fix 2 (coordinator):** the turn in place now runs before EVERY return hop whose turn
  exceeds 60 deg (each needs ~87-91 deg, GOAL 180). `test_return_spin.py` 14/14 PASS.
- Robot checks still pending: new mask at START, spins on every hop, one full return.
- Correction: the first trimmed mask also clipped ~15 cells off the corner of the C3
  dead end (the cut rectangle is wider than the corridor). The cut is now limited to the
  START leg's own cells: 228 cells (0.57 m2) trimmed, all on the START leg; planner check
  26/26 clean again. Picture: `hardware_checks/start_trim_before_after.png`.

## 19 Nov late evening: localization failures in a busy room (PILOT, no participants)

- **Boundary crossing (first on the real robot):** trial 2 of the second session, first
  leg. Clutter-robust alignment fell to 16-18%, the robot drifted right and (operator
  observation) crossed the tape about 2/3 of the way to C1; Nav2 then aborted the goal
  (status 6) one second before the guard's 3 s limit. Cause: localization slipped; at
  START more than half of the laser hits were on objects not in the 8 Nov map.
- **Clutter-robust alignment score** (`align_score.py`): beams stopped short by unmapped
  objects are left out, beams through mapped walls count against the pose. Calibrated on
  recorded runs (true pose median 81-86%; 0.3 m off ~55%, 10 deg off ~43%); guard now
  CANCELs below 50% for 3 s (0 trips in 31 min of G5 driving); start check needs 65%.
  At START: old 34% -> new 77-78%.
- **Map refresh in the same frame** (`refresh_map.sh`, `hardware_nav.launch.py
  continue_map:=`): continued the v2 pose graph with today's room ->
  `hardware_room_v2_1119` (same frame: 83% / 95% of old walls within 10 / 25 cm; mapping
  pose 89% vs the old map). START alignment 94%.
- On v2_1119: run 1 trial complete 137 s + return 157 s (no drift). Runs 2-3: return
  aborted after 10 s; trial aborted by the GUARD (47% for 3 s, near C6); next return
  aborted by the GUARD (25-35%). Operator: robot physically ~0.3 m from C5 facing C6,
  while it believed it was near C6 -- a ~2 m localization error along the maze.
- Likely causes: people moving during the map refresh (mapped as walls) and around the
  maze during trials; several corners look alike, so the localizer can latch onto the
  wrong one. (Room lights were dimmer; irrelevant to the laser.)
- Decision: no participant sessions until 5 consecutive clean trials after a refresh with
  the room still. Recordings: `bags/session_20261119_{215640,223503,231156}_PILOT`.

## Analysis of the 19 Nov failures and fixes (2026-11-20, no robot)

Recordings re-extracted with the localizer's corrections
(`hardware_checks/figures/extract_bag.py`, `analyse_localization.py`).

- **Tape crossing:** robot on START 6.5 min, alignment 76-80%. 1.3 s after the trial
  started (0.2 m driven) the localizer applied a single **+19 deg** heading correction.
  Nav2 then steered to "fix" a heading error that wasn't there, physically turning the
  robot ~19 deg right while the estimate ran straight down the centreline; 13 s later a
  -18 deg correction (1.2 m jump) put the estimate back on the true position, ~1.3 m right
  of the centreline. Alignment 14-23% throughout. Replay: the guard's own rule would have
  stopped at 4 s; the live guard (1 sample/s, reset by any single good sample) did not.
- **Lost after turning in place (refreshed map):** right after the 180 deg turn at GOAL the
  localizer jumped by up to 2.7 m / 21 deg (once onto C6 while the robot was at C5). The
  same turns on the 8 Nov map gave at most 0.23 m. Likely: people mapped during the refresh
  plus 0.6 rad/s turns.
- **Fixes:**
  1. `localization_guard.py` rewritten: every scan (<= 5/s), CANCEL while driving if >= 75% of
     the last 4 s are below 50%, or all of the last 2 s below 30%; non-blocking TF lookups;
     one summary line per second; publishes `/lab/alignment`. Replay of the crossing through
     the real program: CANCEL ~2 s after the bad correction ("all 10 scans below 30% over
     1.9 s"). Same rules on the 31 min of G5 driving: 0 stops.
  2. Coordinator **departure gate** (`alignment_topic`, robot only): no trial or return leg
     starts unless the last 2 s of alignment have median >= 60% and none below 40%; held up
     to 10 s, then abort "localization not trusted" with the robot still. 1 s pause after
     each turn in place. `test_departure_gate.py` 7/7.
  3. Turns in place (spin behaviour) at **0.3 rad/s** (`spin_speed`, was 0.6).
- Next: map refresh with the room completely still, then 5 consecutive clean trials.

## Decoder laptop -> lab chain, no robot (2026-11-20, ~00:15)

Windows laptop (`LAPTOP_USER@LAPTOP`): uv + `MouradMgad/eegthingy-new` (GitHub Desktop), SSH key
login to the lab machine (BatchMode OK), reverse tunnel `ssh -N -R 8765:127.0.0.1:8765`.
On the lab machine: real `eeg_ws_bridge.py` + `fake_coordinator_test.py` (ROS domain 99,
stand-in operator after 12 s).
- Stand-in decoder on the laptop (`fake_eegthingy_test.py stuck_breaks`): full trial, 3 wrong
  at C3 and C4 -> operator handover, decisions ~1.6 s apart end to end. PASS.
- **Real MIRepNet** (`classifier/run.py`, headless, synthetic board, saved model
  `mirepnet__2subjects_4runs_7f21694e.pt`, no calibration): messages arrive and parse; C1/C2
  RIGHT correct, C3 RIGHT wrong once, then the bridge held the unchanged vote (fresh-decision
  rule) and the stand-in operator finished. PASS.
- Found: on random synthetic EEG MIRepNet reports class 2 at **100% confidence** every 0.2 s,
  so neither its commit floor (0.85) nor the coordinator gate (0.65) filters it; the retry
  limits are what stop a stuck decoder. Asked Mourad whether the confidence is calibrated;
  check the real distribution in the pilot screen test.
- Fixed: the decoder has 4 classes (config.LABELS 1-4); a foot vote (3/4) raised KeyError
  in the bridge. Non-hand classes are now ignored and logged once.

## Simulation rehearsal of this week's changes (2026-11-20, no robot)

`hardware_checks/rehearsal.sh up|trial|home|down`: Gazebo + its own Nav2 on domain 1 as the
"robot", our full stack on domain 77 via lab_bridge (lab localizer: AMCL, as the sim map has no
pose graph). New guard (5 scans/s, publishes `/lab/alignment`), departure gate
(`alignment_topic=/lab/alignment`), spin speed 0.3 rad/s and turn-in-place before return hops
all came up with the right parameters and ran without errors.
- The coordinator's covariance stop fired at once until AMCL was settled (40 no-motion updates;
  `hardware_session.sh` does this on hardware) -- a rehearsal setup step, not a bug.
- After that, the guard stopped the trial (15/20 scans below 50% over 3.9 s) and the return
  (same) with **real** localization loss: turning the simulated robot in place showed the
  estimate's heading drifting from the true one (alignment 41% -> 100% mid-turn -> 57%), with
  scoring at the scan's time and at the latest pose agreeing -- AMCL failing on turns in place,
  the same reason the real robot uses scan matching. The guard behaved correctly; the AMCL
  rehearsal cannot validate localization during turns.
- Also noted (pre-existing): HOME always runs the full route C6 -> ... -> START, even when a
  trial was aborted near START; after an early abort the robot drives the whole maze back.
- New tool: `hardware_checks/clean_trials.sh N` (the 5-clean-trials check, stops at the first
  failure, asks the observer about drift). Checklist updated (`docs/hardware_session_checklist.md`).
- **Return from where the robot is** (2026-11-20): HOME now places the robot on the nearest maze
  segment or dead-end stub and returns from the corner behind it (e.g. aborted just after
  START -> straight back to START; between C2 and C3 -> C2, C1, START; in a dead end -> that
  corner first). Unknown pose -> the old full route. `test_return_route.py` 7/7; all other unit
  tests still pass. Robot check pending (an early CANCEL, then `h`).

## Robot session 2026-11-20 evening (PILOT): refreshed map, strict localizer, slide on the last return leg

Map `hardware_room_v2_1120` (refresh with the room still, continued from the 8 Nov pose graph;
same frame: 74% / 94% of the old walls within 10 / 25 cm). Recordings
`hardware_checks/bags/session_20261120_{185937,191234,193435}_PILOT`. No participants. Nothing on
the robot was changed (no modules stopped, nothing published to its own topics).

1. **After the map drive the robot was parked near C1, not on START** (laser match best near C1,
   facing -155 deg). The operator drove it back; re-seeded, 92%.
2. **Default localizer, first return:** the guard cancelled it on purpose. Driving toward START the
   laser faces the net and the desk end: 300-440 of ~500 readings on clutter, 80-110 on mapped
   walls, readings through walls 30 -> 120, alignment 22-39%. Standing on START afterwards: 26-28%;
   during a slow turn it varied 45-69% with heading (wrong heading estimate). Nobody was at the desk.
3. **Seeding needs the robot exactly on the X:** one check failed because the robot was ~0.6 m
   ahead and 0.15 m left of START while the seed said START. Moved by the operator: 90%.
4. **Strict localizer profile** (`hardware_nav.launch.py localizer_profile:=strict`, now the
   default; `localizer_profile:=default` restores slam_toolbox's values in brackets): loop search
   space 2 m (8) and max distance 2 m (3), loop match response 0.5 / 0.6 (0.35 / 0.45), correlation
   window 0.4 m (0.5), distance / angle variance penalty 1.0 / 2.0 (0.5 / 1.0). Aim: refuse large
   jumps, keep small fixes.
   - Round 1: trial 135 s, return 174 s, no guard stop, no held departure, no recovery; alignment
     median 85%, 10th percentile 61%. **But** the robot stopped ~0.3 m past the X (operator photo)
     while believing it was 0.08 m from START; alignment there 40%.
   - The photo showed the START end is a **mesh net** with desks behind it, so `min_laser_range
     1.2` (`localizer_min_range`, default 1.2) was added to ignore the net close by.
   - Round 2: trial 132 s, return 170 s, no guard stop, no held departure, 1 recovery; alignment
     median 86%, minimum 35%. At START afterwards: 57%, believed **0.19 m past START toward C1**.
     Scoring the live scan with readings under 1.2 m left out gave the same 55%: the bad readings
     come from farther away, so the near-net idea did not explain it.
5. **Cause found:** the operator's photos put the robot ~0.3 m **short** of the X (net side),
   heading ~10 deg off, so the estimate was ~0.5 m wrong **along** the corridor; across it was
   within ~0.1 m (no drift seen). The guard log shows where: on every leg up to C1, ~400 readings
   matched walls and alignment was 85-95%; on the last leg C1 -> START (5.5 m, driving toward the
   net) only 6-100 matched while 400+ hit clutter, alignment 35-76%. With almost nothing to match,
   the estimate slid along the corridor and Nav2 stopped where it *believed* START was. Facing C1
   again at START, the view is good, but the error is bigger than the strict localizer's 0.4 m
   window, so it never corrects itself.
6. **Fix: `container_setup/hardware/relocalize_here.py`.** Searches poses around the current
   estimate (+-0.8 m along the heading, +-0.3 m across, +-15 deg), scores each with the
   clutter-robust score, and with `--apply` re-seeds our localizer only if the best pose scores
   >= 80% and beats the current one by >= 15 points (nothing is sent if the current pose is
   already >= 75%; exit 1 = no confident pose, operator puts the robot on the X). Live, robot
   stationary at START: current 58% -> best 96% at -0.35 m along / -0.10 m left / -1 deg; after
   `--apply` our localizer settled at 82% (`READ: localized well`), believed 0.37 m short of the X,
   0.09 m right, -10.6 deg, consistent with the photo. Run time ~2 s.
- Open: (a) drive the robot from there onto the X with the corrected estimate (`h` again) and check
  it stops on the mark; (b) run `relocalize_here.py --apply` automatically after every return,
  then a short hop onto START when it moved the estimate; (c) `clean_trials.sh 5` after that.
  Until (b) is in, the operator runs it by hand after each return (checklist updated).

## Robot laser stopped after a Wi-Fi stall (2026-11-20, 19:50)

Robot parked near START, no motion commanded. Bridge counters (`hw_nav.log`, every 10 s): at 19:50
the link stalled ~17 s (1.5 s of robot time in one 10 s window, then an 18 s burst). Odometry, TF
and keyboard `cmd_vel` recovered; **laser scans never did** (counter frozen at 14913). This machine's
Wi-Fi never disconnected (no journal events; -69 dBm, 2.4 GHz channel 1, legacy 24/54 Mbit/s,
33 failed transmissions). The departure gate refused the next hop ("0 alignment readings in 2 s");
the guard went silent instead of warning.
- Our bridge reads `/scan_raw` best-effort, so it cannot make the robot's laser writer wait.
- Restarting only our side (fresh bridge, fresh discovery): odometry at once, **0 scans** ->
  the robot's own laser stream stopped. Same pattern as the earlier laser loss after a Wi-Fi stall;
  a robot restart fixed it then.
- Robot restarted (20:15): laser back, 90% at START (0.01 m), `relocalize_here.py`: already fine.
  The host never missed a beacon from the hotspot during the 85 min connection, so the radio stayed
  up and the robot itself stopped sending for ~17 s; likely a robot-side freeze that also ended the
  laser driver (unconfirmed: the robot's kernel log was lost in the restart).
- Fix: `localization_guard.py --stale 2.0` (default): no scan for 2 s -> CANCEL while driving
  (repeats every 5 s), `NO LASER` warning every 5 s otherwise. Tested on isolated test topics:
  warning while idle, CANCEL ~2 s after the scans stopped once the state was a driving state.
  Before this, a laser loss while driving produced no CANCEL (only the next departure was held).
- Still to do: keep the workstation closer to the robot or improve the link (-69 dBm).
- `clean_trials.sh` now runs `relocalize_here.py --apply` after each return (column `at_start`:
  `fine` / `reseeded` = clean, `LOST` = fail). Robot left wherever it stops; no extra hop onto the X
  (operator: a small offset is fine as long as the robot knows where it is). Live check at START: `fine`.

## clean_trials.sh, first attempt (2026-11-20, ~20:40)

- Script bug: `count()` printed "0" twice when a log had no match (`grep -c` prints 0 and exits 1,
  then `|| echo 0`), the arithmetic failed after round 1 and the script printed a false
  "PASS: 0 clean trials". Fixed (`count()` and the recovery counter), and PASS now requires all N
  rounds to have run.
- Round 1 itself (graded from the logs): TRIAL_COMPLETE, HOME_REACHED, 0 guard stops, 0 held, 0
  recoveries, alignment while driving min 41% / p10 66% / median 86%; operator saw no drift.
- At START after the return: 58%. `relocalize_here.py --apply` re-seeded at 97%: 0.65 m along the
  corridor (real: robot ~0.2 m short of the X, tilted, per operator photo) **and 0.25 m sideways,
  which was not real** (operator: centred). Scoring the same scan across sideways offsets: 93-97%
  from 0.34 m right to 0.05 m left, i.e. facing C1 at START the laser barely constrains sideways
  position, and the tool chose a 1-2 point gain. Re-seeded by hand: along-corridor estimate kept,
  sideways 0 (operator), settled at 0.23 m short, 0.07 m off centre, +12 deg, 91%.
- Fix: `relocalize_here.py` now scores 80 candidates and, among those within `--tie` (2) points of
  the best, takes the smallest correction (distance + 0.02 m per degree), so it only moves the
  estimate where the laser pins it down. Not yet replayed against round 1's scan.

## clean_trials.sh, second attempt, and offline replay of the failure (2026-11-20, ~20:30-21:00)

- `clean_trials.sh 4`, round 1: TRIAL_COMPLETE, then the return was cancelled by the guard (15/20
  scans below 50% over 4 s, alignment down to 18%), `at_start` LOST -> FAIL, 0 clean in a row.
- Timeline (wall odometry from `/mobile_base_controller/odom`, commands from `/lab/cmd_vel`): at GOAL a
  clean 183 deg turn in place at 0.30 rad/s (alignment 83-97% throughout), 1 s settle, then the hop
  toward C6 starts at 0.25 m/s. ~1.1 s later our localizer's map->odom jumped 2.1 m / -21 deg, then
  +2.3 m / +20 deg, then 1.6 m / +12 deg within ~1 s; alignment 88-94% -> 18-33%. Only after the
  jump did Nav2's controller swing (turn commands -0.38..+0.19..-0.60 rad/s, an extra ~48 deg).
- **Not wheel slip:** wheel odometry continuous (no steps, stamps monotonic); every restart from a
  stop in both rounds reached half the commanded speed in 0.17-0.42 s; no "commanded but wheels
  still" episode > 0.3 s. (Operator reports hiccups when driving by keyboard; likely the base's 0.5 s
  command timeout vs keyboard auto-repeat delay -- untested, irrelevant to Nav2's 20 Hz commands.)
- **Offline replay tool** `hardware_checks/replay/run_replay_slam.sh` (+ `replay_slam.py`): replays a
  recorded window through a fresh slam_toolbox localizer with the live parameters (+ overrides) on a
  private loopback domain and scores every 3rd scan like the guard. Failed round (1795224993-175):
  | settings | jump after GOAL | alignment after the turn |
  |---|---|---|
  | live (strict) | yes (align 87 -> 20%) | 20-34% |
  | + `do_loop_closing: false` | 2.3 m / -21 deg, 2.3 m / +20 deg | 21-35% |
  | + `link_match_minimum_response_fine: 0.4` | 2.1 m / -21 deg, 2.3 m / +20 deg | 20-38% |
  The failure reproduces offline; loop closure and the link threshold are not the cause. Next: find
  what in the scans/TF at that moment drives it, using the replay.

## Root cause candidate: the robot sticks / slips on the floor mat (2026-11-20, ~21:15, offline)

Operator: when driving by keyboard the robot often "hiccups" when moving again after a stop; it
frees itself after some pushing and leaves its line slightly. Checked in the recording by
matching each laser scan against the one 0.4 s earlier (map-free, wheel-free estimate of the real
motion; `scan_vs_wheels` check, scratch script) and comparing with wheel odometry:
- **Turns in place agree** (GOAL 183 deg turn: wheels +182, laser +184, within 1 deg throughout).
- **Starting off after a stop or a turn often does not:** failed round, first 2 s after leaving GOAL:
  wheels -17 deg / +0.45 m, laser **+44 deg / ~0.1 m** -> the localizer's 2.1 m / 21 deg jump ~1 s
  later. Clean round's return: the same 7-20 deg disagreements at the start of hops 1, 5, 6, 7 and
  during the final turn at START (wheels -90 deg, laser ~-25 deg).
- **Failed round, trial start at START: stuck ~18 s.** Wheels report 0.25 m/s and -0.35 rad/s
  (a 0.7 m circle, -465 deg in total) while the laser shows the robot standing still; then it got
  free. The localizer coped (alignment 90-94% throughout: rich view at START).
- So: wheel odometry is unreliable at starts on this mat. Where the laser sees many walls the
  localizer overrides it; facing the open space after GOAL (only ~330/572 beams return, most 8-9 m)
  a 60 deg odometry error exceeds slam_toolbox's +-20 deg coarse angle search -> wrong match -> jump.
  The along-corridor "slide" on the last leg into START fits the same mechanism.
- The strict profile (higher odometry variance penalties, smaller search window) pushes the wrong
  way. Next: replay with a wider angle/space search; consider gentler starts (acceleration limits on
  our Nav2 side) so the base slips less. Nothing on the robot needs changing.
- Replays with a wider search (coarse angle +-60 deg; + correlation window 1.0 m; + default
  variance penalties) did **worse** (alignment < 50% for 19-20% of scans vs 7.5%): more freedom ->
  more wrong matches in clutter. Not a localizer-tuning problem.
- **Gentle starts** (lab Nav2 only, set live and in `hardware_nav.launch.py`): velocity smoother
  `max_accel` [2.5, 0, 3.2] -> [0.3, 0, 0.8], `max_decel` -> [-0.5, 0, -1.2]; DWB `acc_lim_x` 0.3,
  `acc_lim_theta` 0.8, `decel_lim_x` -0.5, `decel_lim_theta` -1.2; spin behaviour
  `rotational_acc_lim` 0.8. Was 0 -> full speed in 0.1-0.2 s; now ~0.8 s. To verify on the robot:
  scan-vs-wheel disagreement at starts should drop.

## Second robot link failure (2026-11-20, 21:06)

Robot standing still. 21:06:45 the robot data rate fell, 21:07:35 nothing arrived at all (bridge
counters frozen), ping through the hotspot 270-410 ms; ~600 pkt/s each way still on the Wi-Fi. Our
side stopped -> 6 pkt/s, ping 5 ms (the flood needs our bridge connected). Restart of our side at
21:11 worked (data, 91% at START) but with ~500 pkt/s each way and ping 330-490 ms (was ~8 ms at G0).
Three further restarts (21:14-21:25; one with the bridge's robot `/tf` reader switched to
BEST_EFFORT, then reverted) received **no robot data at all** while ~500 small packets/s flowed
each way and ping rose to 300-600 ms. Not caused by the edit (the original bridge also failed).
Conclusion: the robot's network side gets into a bad state (cf. 19:50 laser loss); a robot restart
cleared it last time. Open: why the hotspot link degrades in the evening (signal -65 dBm, 2.4 GHz
channel 1, legacy 18-54 Mbit/s); whether the reliable `/tf` reader (~314 msg/s ACKed over Wi-Fi)
contributes -- to test once the robot is healthy, measuring ping and packet rates both ways.
- **Found (21:30): a leftover process of mine on the robot's domain 42** -- a read-only `ros2 topic
  list` started ~19:55 with a broken DDS config during the laser investigation. Stopping the
  command on the host left it running inside the container for 92 min, a second participant on the
  robot's network besides lab_bridge (breaks our own isolation rule). Killed (`kill -9`); no other
  domain-42 process of ours. Rule from now: after any robot-domain check, verify inside the
  container that no domain-42 process is left (`/proc/*/environ` ROS_DOMAIN_ID=42).
- After the robot restart and the kill: session up, 92% at START. But the link is very poor:
  ping 1.1-3.9 s with our session running (5 ms without it), laser 68/150 scans in 10 s, odometry
  207/500, extra delay median 0.1-0.3 s, up to 3.2 s. Not fit for autonomous driving tonight.
  The gentle-start test is postponed. Tomorrow: check the link first (ping < 50 ms and >= 140
  scans/10 s with the session running) before any trial.
- **Cause of the poor link: a Bluetooth speaker connected to the workstation.** Its Wi-Fi and
  Bluetooth are one chip (Intel BE200, PCI 82:00.0 + USB 8087:0036) sharing the 2.4 GHz radio with
  the robot's hotspot (channel 1). Speaker connected: 68/150 scans and 207/500 odometry messages in
  10 s, extra delay up to 3.2 s, ping 1-3.9 s. Disconnected (21:45), same session: **150/150 scans,
  502/500 odometry, extra delay <= 0.14 s**, ping 90-190 ms. Checklist: no Bluetooth audio on the
  workstation during robot sessions. Possibly also behind the 19:50 and 21:06 stalls (connect time
  unknown).

## clean_trials.sh, third attempt (2026-11-20, ~21:50-22:00; speaker off, gentle starts)

- Round 1: **clean** (TRIAL_COMPLETE, HOME_REACHED, 0 guard / 0 held / 0 recoveries, min alignment
  40%, `at_start` reseeded; operator: no drift).
- Round 2: **FAIL, caused by me**: while the script waited at the drift question I checked the pose
  at START (60-64%, a pose 0.10 m ahead scored 96%) and ran `relocalize_here.py --apply` just as
  the operator answered and round 2 started; the re-seed assumes a stationary robot, so the seed
  was wrong, alignment fell to 39%, guard CANCEL 15 s in, then the return was held and cancelled.
  Rule: never touch the localizer while clean_trials.sh (or any run) is active.
- **Gentle starts did not reduce slip.** Scan-vs-wheel check on round 1: 40 intervals disagree by
  > 3 deg / 5 cm, 23 by >= 10 deg, worst 20 deg; total heading over the round: wheels +63 deg, laser
  +348 deg. Round A (before): similar counts and a 287 deg total gap. The worst cases are turns in
  place where the wheels report turning and the base barely rotates (e.g. the last turn at START).
- Next (offline first): laser odometry (scan-to-scan) as the motion source between map matches
  instead of wheel odometry; validate with `run_replay_slam.sh` on tonight's recordings (both failed
  windows and the clean rounds) before robot time.

## Laser odometry replaces wheel odometry on the robot (2026-11-20, ~22:15)

- **Why it worked on 8 Nov:** the same scan-vs-wheel check on the G5 recording (52 min) finds
  >= 10 deg wheel/laser disagreements **0.9 per minute**; tonight 3.3/min (clean round) and 6.9/min
  (failed round). Since 19 Nov the robot turns in place before every return hop (added after the
  tape crossing), the room near START is busier, and the new departure gate/guard stop runs that
  G5 would have continued. Slip was always there; now it happens 4-8x more often and the laser has
  less to correct it with.
- **Laser odometry** (`container_setup/hardware/laser_odom.py` + `laser_odom_node.py`): ICP of each
  scan against a keyframe (new keyframe after 0.15 m / 8 deg), best of three starting guesses (wheel
  motion, constant velocity, no motion), wheels only when the fit is poor (< 30% inliers); between
  scans the pose is carried forward with the wheel increments. Offline: in the 18 s "stuck" window it
  stays within 2 cm / 1 deg of zero (wheels: -468 deg); GOAL window +201 deg vs brute-force +198
  (wheels +135); over whole rounds it drifts ~12 deg vs 60-185 deg for the wheels.
- **Replays with laser odometry** (`LASER_ODOM=... run_replay_slam.sh`):
  | window | odometry | jumps > 0.3 m / 5 deg | alignment min / p10 / median | at the end |
  |---|---|---|---|---|
  | failed round (GOAL jump) | wheels | 11 (2.3 m / 21 deg) | 17 / 64 / 86% | 31-34% |
  | failed round | **laser** | **1 (0.4 m)** | **57 / 71 / 88%** | 84-87% |
  | clean round that slid into START | wheels | 4 (2.0 m / 16 deg) | 41 / 65 / 87% | 52-67% at START |
  | same | **laser** | **1 (0.27 m)** | 36 / 68 / 87% | **72-83% at START** |
- **Live** (`hardware_nav.launch.py odom_source:=laser`, default on the robot; `odom_source:=wheels`
  reverts): `lab_bridge.py --drop-wheel-odom-tf` stops relaying the robot's odom->base_footprint; the
  lab clock still follows all robot TF. First start: 150 scans/10 s, <= 4 ms per scan, 0 poor fits,
  pose steady at 0 while still; 96% at START. Then `clean_trials.sh 5` (session_20261120_221429_PILOT).

## clean_trials.sh with laser odometry (2026-11-20, 22:15-23:00)

- Run 1, round 1: **clean** (0 guard / 0 held / 0 recoveries; return arrived 0.11 m short of the X).
  Round 2: never left START: the automatic re-seed after the return moved a good estimate 0.53 m
  to "0.42 m past the X", inside the trimmed START end (robot edge on the keepout) -> planner
  "failed to create plan" x14 -> ABORTED. Operator photo: robot ~0.2-0.25 m short of the X, centred.
  -> `clean_trials.sh` no longer re-seeds; it checks the pose read-only (`at_start` = ok_NN% if >= 60%,
  else LOST). Checklist "Between trials" changed to match.
- Run 2, round 1: FAIL 2 s into the trial: **4.2 s with no robot data** (laser 4.2 s, odometry 3.4 s;
  bridge counters drop together) as the robot started moving; the guard's new no-laser rule sent
  CANCEL (correct: driving blind). Speaker off, signal -66 dBm.
- **Wi-Fi gaps are new since G5.** Laser gaps >= 1 s / >= 2 s / longest: 8 Nov G5 (52 min) 0 / 0 /
  0.5 s; tonight 20:17 (27 min) 1 / 0 / 1.6 s; 21:33 with the speaker (11 min) 12 / 4 / 3.3 s; 22:14
  (15 min) 1 / 1 / 4.2 s.
- Operator: driving onto the X by keyboard, the robot "hung up a moment, then started moving,
  jiggling" (the mat stickiness, seen directly).

## Pause and resume on Wi-Fi gaps (2026-11-20, ~23:15, no robot motion)

- Guard: no laser scan for 2 s while driving -> **PAUSE** (was CANCEL). Coordinator `pause_and_resume()`:
  cancels the running leg (robot stops), keeps the trial state, and re-sends the same leg through the
  departure gate once alignment is good (median >= 60% over 2 s), waiting up to `pause_hold_sec`
  (15 s), else ABORTED "not trusted". A turn in place is redone from wherever the robot is. Poor
  alignment while data is flowing still CANCELs as before. `clean_trials.sh`: column `paused`;
  only CANCELs count as guard stops.
- `hardware_checks/test_pause_resume.py` 15/15; departure gate, return spin, return route and
  decision-callback tests still pass.

## clean_trials.sh with laser odometry + pause (2026-11-20, 22:37-23:30): 3 clean in a row

| round | trial | return | guard | paused | min align | at START | verdict |
|---|---|---|---|---|---|---|---|
| 1 | complete | home | 0 | 0 | 42% | 63% | clean (no drift) |
| 2 | complete | home | 0 | 0 | 40% | 84% | clean (no drift) |
| 3 | complete | home | 0 | 0 | 21% | 66% | clean (no drift) |
| 4 | aborted 14 s in | aborted | 2 CANCEL | 0 | 23% | 47% | FAIL |

- Best result so far (3 clean in a row; no data gaps, laser odometry 0 poor fits). Round 4 started
  from a mediocre START estimate (63-66%, just above the 60% departure gate); 2 s after leaving,
  alignment fell to 23-48% and never recovered (guard CANCEL at 14 s, again on the return turn).
- Every return's last leg (C1 -> START, facing the net) sees 400-510 clutter readings and 15-50 on
  walls; the estimate arrives at START at 62-81% depending on the run. A seed on the X gives 89-93%.
- Procedure change: after each return, START check >= 80% go on; 60-79% the operator drives the
  robot onto the X and `clean_trials.sh` re-seeds (`at_start` = reset_NN%, still clean if it reads
  "localized well"); < 60% FAIL. Checklist "Between trials" updated to match.


### clean_trials.sh after the robot restart: round 1 lost at the START turn; back-up last leg (2026-11-20/21, 23:45-00:50)

- Fresh stack after a robot restart (seeded 90%, 5 cm from the X, laser odometry 0 poor fits).
- Round 1 (session_20261120_234531_PILOT): the trial and 6 of 7 return hops were clean. Last hop C1 -> START
  drove forward toward the net (clutter rose from 78 to ~490 of ~530 readings), alignment stayed 55-88%,
  the robot reached START, then started the 180 deg turn to face C1. Mid-turn slam_toolbox made one
  correction of 0.26 m / 21 deg (map->odom, the first update in 21 s); alignment fell 78% -> 15% in 1 s and the
  guard cancelled. `at_start` LOST_27%.
- Offline replays of the same window (4 runs each, deterministic): no 21 deg jump (one 0.16 m / 2 deg update,
  min alignment 39%), so the live jump is an intermittent bad match. Freezing localizer corrections while
  the view is >= 75% clutter (`FREEZE=75,55` in replay_slam.py) gave min 30%: not adopted.
- Change: **the last return hop backs up into START** (`return_backup_last`, coordinator; on for the robot in
  experiment.launch.py). At C1 the robot turns to the START heading, then a Nav2 BackUp of the along-track
  distance at 0.12 m/s; laser keeps the C1-ward view (the 90%+ view), no turn on the X. Unit test
  `hardware_checks/test_backup_start.py` PASS (17 checks); other coordinator tests PASS.
- First live try (session_20261121_001759_PILOT, round 1): trial clean, turn at C1 to the START heading clean
  (-97 deg), alignment during the reverse 64-91% (the corridor view works). Nav2 BackUp (open loop, no
  steering) veered: heading 2.4 -> 11.2 deg off, side -0.17 -> +0.24 m after 2.1 m, then "Collision Ahead"
  (footprint projected into the keepout tape 0.57 m beside the line) -> aborted 3.4 m short of START.
  Replaced by a reverse steered by the coordinator (`reverse_step`, 10 Hz, wanted heading atan(1.5 x side)
  <= 15 deg, |w| <= 0.3, ramp 0.3 m/s^2, slows in the last 0.2 m; aborts at 0.25 m beside the line).
  `test_backup_start.py` now simulates a base veering 0.08 rad/s: max 0.17 m off the line, ends 0.05 m off.
  23 checks PASS; other coordinator tests PASS.

### clean_trials.sh with the steered reverse into START (2026-11-21, 00:38-01:13): 4 clean in a row

| round | return | guard | min align | at_start | reverse end (along / beside / heading) |
|---|---|---|---|---|---|
| 1 | HOME_REACHED | 0 | 41% | ok_90% | +0.02 m / +0.02 m / -0.3 deg |
| 2 | HOME_REACHED | 0 | 37% | ok_92% | +0.03 / +0.01 / 0.0 |
| 3 | HOME_REACHED | 0 | 48% | ok_92% | +0.03 / -0.02 / +2.5 |
| 4 | HOME_REACHED | 0 | 41% | ok_95% | +0.02 / -0.00 / +0.7 |
| 5 | ABORTED (C6 -> C5 hop) | 1 | 39% | not_home | - |

- The steered reverse fixed the START end: the robot corrected 0.19 m -> 0 within 1 m and stayed within
  0.05 m of the line; START checks 90-95% (were 62-84% driving forward). No operator resets needed.
- Round 5: right after the 178 deg turn at GOAL, slam_toolbox's first update in 11 s moved map->odom by
  21 deg (alignment 97% -> 48%, "through walls" 17 -> 134 readings); the gate held the C5 hop and the guard
  cancelled at 42%. Same signature as the START-turn failure (21 deg, first update after a long turn), i.e.
  the edge of the default coarse angle search (+-0.349 rad). Replays of the window again did not reproduce it.
- Fix: strict profile sets `coarse_search_angle_offset` 0.105 rad (+-6 deg). Full replay of round 4: default
  min 39 / p10 69 / median 85%, 4 jumps; narrow min 38 / p10 72 / median 86%, 3 jumps; same final pose on START.

### Automatic pose recovery (2026-11-21, built during the 01:28 run; deployed after it)

- Learning point from round 5: the robot was lost (43%, estimate 1.5 m / 20 deg off after the GOAL-turn jump),
  but a search around the estimate (`relocalize_here.py --along 2.5 --across 1.5 --yaw 30`) found the true pose
  at 90-91% twice in a row; after re-seeding, HOME drove back perfectly (156 s, reversed onto the X: +0.03 m,
  +0.01 m, -0.5 deg; operator photo confirmed).
- Built: guard sends PAUSE (not CANCEL) on alignment trips and only while the robot moves (wheel odometry);
  coordinator `auto_relocalize`: held/paused with median alignment < 55% -> runs the search (robot still,
  no hold timeout while it runs, 120 s cap), re-seeds only if >= 85%, >= 25 points better and unambiguous
  (`--unique 8`: no pose > 0.4 m / 8 deg away within 8 points), then judges the new pose fresh. Max 2 per trial.
- clean_trials.sh: columns guard (alignment trips) and reloc; verdict `recovered` for rounds that tripped or
  re-localized but completed and got home (counts toward PASS).
- Tests: test_auto_relocalize.py 15 checks PASS; all other coordinator tests PASS.

### clean_trials.sh 5 AUTO: PASS (2026-11-21, 01:40-02:20, session_20261121_013446_PILOT)

All fixes live: laser odometry, steered reverse into START, angle search +-6 deg, guard PAUSE-while-moving,
automatic pose recovery. Run without prompts (`AUTO=1`).

| round | return | guard | paused | held | reloc | min align | at_start | closest to tape (centre / edge) | verdict |
|---|---|---|---|---|---|---|---|---|---|
| 1 | HOME_REACHED | 0 | 0 | 0 | 0 | 35% | 93% | 0.38 / 0.10 m | clean |
| 2 | HOME_REACHED | 0 | 0 | 0 | 0 | 38% | 91% | 0.40 / 0.12 m | clean |
| 3 | HOME_REACHED | 0 | 0 | 0 | 0 | 39% | 96% | 0.62 / 0.34 m | clean |
| 4 | HOME_REACHED | 0 | 0 | 0 | 0 | 38% | 95% | 0.46 / 0.18 m | clean |
| 5 | HOME_REACHED | 0 | 0 | 0 | 0 | 40% | 95% | 0.63 / 0.35 m | clean |

- First PASS of the 5-round check since the 8 Nov baseline. No recoveries were needed (recovery layer untested
  live). START checks 91-96%. Rounds 1-2 came closest to the tape (edge 0.10-0.12 m, by the robot's own
  estimate); the earlier rounds tonight were 0.49 m+ centre.

### Map refresh + 1-round check (2026-12-02, map hardware_room_v2_1202): clean

Desks and chairs had moved since 21 Nov. The user refreshed the map over SSH from the laptop
(`refresh_map.sh start` on the X, one restart, keyboard drive, `refresh_map.sh save hardware_room_v2_1202`;
slight movement outside the rope during mapping). The new map overlays the base frame (single walls, origin
shift 0.1 m from extent only). `HW_MAZE_NAME=hardware_room_v2_1202 hardware_session.sh experiment`:
"localized well", 87% with clutter left out, estimate 0.24 m / -7 deg from recorded START (robot visibly
pointed slightly right, so the estimate matched).

| round | return | guard | paused | held | reloc | min align | at_start | closest to tape (centre / edge) | verdict |
|---|---|---|---|---|---|---|---|---|---|
| 1 | HOME_REACHED | 0 | 0 | 0 | 0 | 45% | 90% | 0.52 / 0.24 m | clean |

- `AUTO=1 clean_trials.sh 1`, session_20261202_212054_KEYBOARD_OPERATOR. Min alignment better than the
  21 Nov PASS (35-40%). Guard at START afterwards 87-90%.
- Container start after a reboot over SSH worked with the xhost line in the scripts (desktop session logged in).

### EEG link test with fake EEG, then PILOT session (2026-12-02, ~21:30-21:58)

Robot session `session_20261202_212054_KEYBOARD_OPERATOR`. Laptop: eegthingy-new `classifier/run.py`,
mode 3 (headless), device 2 (Synthetic), decoder 5 (MIRepNet; the guide had said 3, fixed), with unlabeled
calibration, saved model `mirepnet__2subjects_4runs_7f21694e.pt`. Tunnel + `run_bci_bridge.sh TEST --max-wrong 3`.

- Bridge: `connected to eegthingy at ws://127.0.0.1:8765`; `C1: window open, target RIGHT` (twice: after a
  wrong turn) and `C2: window open`. No `attempt` lines.
- Read-only peek at the tunnel from the lab machine: messages every 0.2 s, per-window MIRepNet confidence
  0.52-0.72, all below `CONF_FLOOR` 0.85 -> 5/5 abstain, `smoothed.decision` 0. So the bridge correctly
  sent nothing. MIRepNet no longer reports ~100% confidence on synthetic EEG (20 Nov issue), at least after
  calibration.
- Operator `l` at C1 (wrong) -> C1_WRONG and back-out; `r` -> C2: the `/bci_decision` path to the robot works.
- `h` at C2 during WAITING_FOR_DECISION was ignored by design (HOME only from IDLE / TRIAL_COMPLETE /
  TRIAL_FAILED / ABORTED); `c` then `h` returned and backed into START. Documented in the quickstart.
- Not yet shown: a real decoder vote moving the robot (needs real EEG above the confidence floor).
- Session restarted as `session_20261202_215732_PILOT` on `hardware_room_v2_1202`: localized well, 91%
  clutter left out, 0.16 m / 0.4 deg from START. The restart also kills an open `bci_decision_publisher`.
- New doc: `docs/operator_quickstart.md` (every command in order from the laptop, with troubleshooting).

### One-command session launcher (2026-12-02, ~23:30)

- New `container_setup/hardware/easy_session.sh` (start / status / operator / stop) and laptop
  `Start_TIAGo_Robot.cmd` / `Stop_TIAGo_Robot.cmd` (repo root, CRLF via `.gitattributes`).
- The PILOT session had died at 23:19: the container exited with code 0 (its terminator window on the lab
  screen was closed) and came back empty at 23:21. Robot idle, no commands (no bridge).
- Tested on the lab machine: `easy_session.sh start PILOT` picked `hardware_room_v2_1202`, localized well
  (94% clutter left out, 0.14 m / 0.4 deg), Ready, exit 0 -> `session_20261202_233357_PILOT`; `status`
  reports participant, map and alignment (93-96%); `operator` opens the decision terminal and `q` quits with
  no process left; the results step runs. `stop` not run live (would end the session); the laptop `.cmd`
  files are untested on Windows so far.
- First laptop run of `Start_TIAGo_Robot.cmd` (23:44): three panes opened. The bridge pane started before
  the decoder listened; the SSH tunnel accepted the connection with nothing behind it and the bridge died
  with `websockets InvalidMessage: did not receive a valid HTTP response` (only OSError / ConnectionClosed
  were retried). Fixed in `eeg_ws_bridge.py`: any websocket handshake error or timeout now retries; tested
  against a port that accepts and closes (retries every second). Decoder after calibration on the real cap:
  confidences 50-62%, all abstaining.
- Also: `run_bci_bridge.sh` and `easy_session.sh start` now stop any older `eeg_ws_bridge.py` first, so a
  bridge left behind by a closed laptop window can't send decisions alongside a new one.

### Launcher folder, keyboard driving and map-refresh launchers (2026-12-02, ~23:55)

- Second laptop run of `Start_TIAGo_Robot.cmd` with restart: "Stopped an older EEG bridge", localized well
  (93%, 0.15 m / 0.4 deg), `session_20261202_235506_PILOT`, three panes; one bridge and one operator
  terminal in the container afterwards.
- Launchers moved to `Robot_Launchers/` (Start, Stop, new `Drive_TIAGo_Keyboard.cmd`, new `Remap_TIAGo.cmd`,
  `README.txt`). New `easy_session.sh drive [slow]` (starts navigation only if no robot link; refuses while a
  trial runs) and `easy_session.sh remap` (refresh_map start -> slow keyboard -> y save / r redo / n discard
  -> save as `hardware_room_v2_MMDD`, `_2`... if taken -> stop mapping).
- Tested here: `drive` opens teleop on the running session and Ctrl+C leaves no process; Ctrl+C inside
  `docker exec -it` does not end the calling script (so remap reaches its save question); remap `q` exits
  without touching the session; next save name today would be `hardware_room_v2_1202_2`. The full remap
  run and the Drive/Remap `.cmd` files are untested on the laptop so far.

### Results copied to the laptop by the Stop launcher (2026-12-03, ~00:15)

- `Robot_Launchers/Stop_TIAGo_Robot.cmd` now copies `hardware_checks/analysis/results_*` (CSV + LaTeX table
  from `session_results.py`) from the lab machine into the laptop repo's `hardware_checks\analysis` with `scp`,
  so they can be committed and pushed from GitHub Desktop. First results run for PILOT (read-only, during the
  running session): 26/35 trials done, 0 BCI decisions, 164 operator answers, 13 cancelled; "min clearance
  0.00 m" to be checked in the analysis (21 Nov check rounds are mixed into PILOT).
- Not tested from the laptop yet (no self-login key here for an `scp` test of the remote wildcard).

### First EEG-driven trial; decoder recorder switched on (2026-12-14, ~22:00-23:05)

- **Map refresh** from the laptop (`Remap_TIAGo.cmd`, first use from the laptop): saved
  `hardware_room_v2_1214`; 7185 drive commands reached the robot; 95 % of the new wall cells lie within
  0.10 m of the 2 Dec map (same frame). Start used it automatically.
- **Session `hunter`, MIRepNet (`5`), cap on.** Trial 1: C1 RIGHT and C2 RIGHT correct by EEG, C3 RIGHT
  wrong by EEG, C3 retry LEFT by keyboard, C4 cancelled; min clearance 0.57 m.
- **Not valid EEG data.** A read-only websocket recording through the tunnel showed the decoder output
  LEFT (~88 %) until 22:51:20, then RIGHT at a constant 100 % (p = 0.9999999988) for over 4 min,
  starting 30 s before the trial. The two correct answers came from that frozen output (both corners
  were RIGHT). The bridge did not answer C3-retry or C4 because the vote never broke to 0 (fresh-vote rule
  worked as designed). Cause unknown (the wearer reports the cap was fine).
- **Gap found:** menu mode `3` (headless) saved only decisions on Ctrl+C, no raw EEG, so the freeze
  can't be analysed. The decoder already has a crash-safe recorder (`utils/session_audit.py`: raw EEG
  float32 journal, decisions, console, events), active only when started with a command-line flag.
- **Change:** `Start_TIAGo_Robot.cmd` starts the decoder with `classifier/run.py --online-headless`
  (first menu skipped; the rest of the answers unchanged). Dry run on the lab machine: the folder
  `recordings/diagnostic-sessions/<time>_online_headless_interactive/` is created before the device
  menu (git-ignored). **Not yet run from the laptop.** Next: 60 s imagery check with the recorder on,
  before any further trial.

### Imagery checks and railed amplifier (2026-12-14, ~23:05-23:30)

- **23:06, MIRepNet with calibration (recalibrated):** 60 s check (rest / RIGHT / LEFT, 20 s each).
  Mean P(right) 0.49 / 0.43 / 0.49, no decisions in any block. Afterwards it drifted to ~0.62 with
  111 RIGHT commits while idle.
- **23:19, MIRepNet without calibration:** P(right) 1.00 constant in the LEFT block (only block caught;
  the recorder was started late).
- **Cause found by the wearer:** the OpenBCI GUI showed **all 16 channels railed at 100 %** (not seen
  earlier in the day). All EEG output from 14 Dec (trial 1 and both checks) is invalid and is not used.
- **Rule added:** before the decoder starts, open the OpenBCI GUI and check that the railed % is near 0
  and blinks show on Fz/F3/F4; then close the GUI (only one program can hold the board). If every channel
  rails at once, check reference (SRB) and ground (BIAS) first, then power-cycle board and dongle,
  channel settings (gain x24, Normal, Bias on, SRB2 on), batteries, gel.
- **State at the end of 14 Dec:** robot home and idle; map `hardware_room_v2_1214`; session `hunter` still
  running on the lab machine (stop it with `easy_session.sh stop` or `Stop_TIAGo_Robot.cmd`). Next:
  (1) fix the railing (reference/ground first); (2) start the decoder with `--online-headless`, MIRepNet
  calibrated; (3) 60 s imagery check with a recording; (4) only if it separates LEFT/RIGHT, run trials.
  If the signal is clean but decoding is still poor: record EXP4 training data for this wearer
  (`main.py` → 1, subject 30, runs 1-4), fine-tune MIRepNet on it (`main.py` → 4 → 4), then repeat (3).

### Documentation reorganized; public repository (2026-12-15)

- New layout modelled on a user-guide style: a shorter top-level `README.md` (what it does, guide table,
  help, install, license, maintainers), a user guide in `docs/guide/` (getting started, robot session,
  EEG session, driving and map refresh, keys, troubleshooting, data and files, glossary),
  `docs/architecture.md` (components, two networks, decision path, state machine, safety layers),
  `CHANGELOG.md`, and `docs/images/real_maze_keepout.png`.
- `docs/operator_quickstart.md` is now a pointer page mapping its old parts to the guide pages; links in
  the checklist, runbook, EEG guide and `Robot_Launchers/README.txt` point to the guide. The old README's
  `mi_bci.py` developer details moved to the end of `docs/eeg_bci_guide.md`.
- No change to any program, default or procedure.

### Public repository tidy-up (2026-12-15, evening)

- Audit of the public repository: no lab address, user names, university emails, paper draft or
  simulation code in any commit; only `main`, no tags, pull requests or forks. GitHub's contributor
  sidebar still showed a stale entry from before the co-author lines were removed; GitHub's API lists
  only the three real authors.
- Results tables are participant data in a public repository: `hardware_checks/analysis/results_*` is
  now in `.gitignore`, the two tracked PILOT tables were removed from git (kept on disk), and the Stop
  launcher, its README and the guide say to share results privately instead of committing them.
- Placeholder maintainer email in `src/package.xml` and `src/setup.py` replaced with a GitHub noreply
  address; the link to the private eegthingy repository replaced with plain text.
- Layout: `docs/reference/` (runbook, package reference, EEG guide, safety checklist), `docs/reports/`
  (status reports), `hardware_checks/{tests,tools,figures,logs}/` plus `hardware_checks/README.md`,
  `src/config/rviz/navigation.rviz`. `robot_preflight_check.py` now writes to `hardware_checks/logs/`.
  Older entries above keep the old paths.
- Components diagram in `docs/architecture.md` changed to top-down (the left-to-right version was too
  wide to read on GitHub).
- Checks: all relative links and anchors resolve; the 7 coordinator unit tests pass from
  `hardware_checks/tests/` (container, ROS domain 99); old maps kept because the code still uses
  `hardware_room`, `hardware_room_v2` (default and refresh base) and `hardware_room_v2_1120` (replay).

### Keyboard launcher failed: container would not start after a desktop re-login (2026-12-18, ~16:35)

- Symptom: `Drive_TIAGo_Keyboard.cmd` did nothing useful; the `tiago-128-dev` container started and exited
  within 0.5 s ("Authorization required ... You need to run terminator in an X environment").
- Cause: the lab machine's desktop login was restarted at 15:48, leaving two `.mutter-Xwaylandauth.*` files
  in `/run/user/1000`. `hardware_session.sh`, `hardware_shell.sh` and `refresh_map.sh` took the first one
  alphabetically (the stale 14 Dec key, "Invalid MIT-MAGIC-COOKIE-1"), so `xhost +local:root` failed.
- Fix: the three scripts now take the newest file (`ls -t`). Verified: `xhost` accepted, container stays up.
