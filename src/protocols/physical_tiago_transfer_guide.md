# Physical TIAGo-128c Transfer Guide

> **SUPERSEDED (2026-09-23)** for the deployment procedure. This guide
> assumed a keepout override would be copied onto the robot (`~/.pal/config`)
> and that `ROS_DOMAIN_ID=42`. Both are out. The project constraint is now
> **no file or code changes on the robot**: navigation runs on the lab
> machine, and the robot's own nav/localization modules are only stopped at
> runtime (`pal module stop`, never `disable`). The domain ID is detected
> from the robot, not assumed. Follow
> `tiago_bci_experiment/container_setup/hardware/README.md` instead. The
> failure-mode notes below are still worth reading as background.

**Status: preparation guide, not a validated runbook.** Everything below is
carried over from what was learned/fixed in Gazebo simulation this session.
None of it has been run against the physical robot yet. Treat this as "what
you need to line up before the first physical attempt," not "follow these
steps and it'll work first try" — the simulation work surfaced several
non-obvious failure modes that very likely have physical-world analogues,
and this doc exists so those aren't rediscovered the hard way on hardware.

Gate **G8** (physical EEG / real subject) is explicitly gated behind
institutional/IRB approval in the test plan — nothing here authorizes
skipping that. This guide covers getting the *robot and navigation stack*
ready; it does not cover human-subjects approval for the BCI side.

---

## 1. What simulation actually validated, and what it didn't

Reusable as-is:
- The state machine, decision-gating logic, and Phase 10 CSV schema in
  `experiment_coordinator.py` — all software, no dependency on sim vs. real.
- The keepout-filter *architecture* (mask + filter_info + KeepoutFilter
  plugin on both costmaps) — this is standard Nav2, works identically on
  hardware.
- The bug fixes and lessons about Nav2 behavior in general — the DWB
  turn-wedging issue, the goal-tolerance dead-zone, the costmap-filter
  blind-spot bug (Nav2 issue #5410) — because these are all
  Nav2/nav2_costmap_2d internals, not simulation artifacts. **Expect these
  same classes of failure on hardware**, not just in Gazebo.

Not transferable as-is — needs to be redone against the real environment:
- The `large_maze_map.png` / `large_maze_keepout_mask.png` files themselves
  — these are literal pixel maps of a Gazebo world that doesn't physically
  exist. You need a real SLAM map of wherever you're actually running this.
- All of the sim-specific AMCL/DWB tuning in `nav_public_sim.yaml`
  (`recovery_alpha_fast/slow`, particle/beam counts, `xy_goal_tolerance`,
  `progress_checker` settings, laser min-range clamping) — these live in a
  **simulation-only** config path and were never ported to the physical
  override file. See §4.
- The corridor-width finding (1.8m was not enough, 2.6m was) — this was
  sized specifically around this robot's `robot_radius` (0.275m) plus the
  path-tracking looseness *this simulation* exhibited. It's a reasonable
  starting point for a physical corridor, but re-verify actual physical
  path-tracking looseness before assuming 2.6m is enough on hardware, which
  will have different noise characteristics than the sim's DiffDrive model.

## 2. Network & DDS setup

- Connect the operator machine to the TIAGo's network (per the existing
  `README.md`: TIAGo Wi-Fi AP at `10.42.0.1`, or whatever your site's
  actual TIAGo network config is — confirm with whoever manages the robot,
  this may differ from the README's placeholder).
- `export ROS_DOMAIN_ID=42` (or the site-standard domain for this robot —
  confirm, don't assume 42 is still correct).
- Set the Cyclone DDS network interface explicitly to the interface actually
  facing the robot (README says `wlp130s0f0` — verify with `ip addr` on the
  day, laptop NIC names are not stable across machines/reinstalls).
- **`ROS_LOCALHOST_ONLY=1` was set throughout every simulation container
  session this project used** (confirmed via `docker inspect`'s env list).
  On hardware this must be `0`/unset — DDS needs to actually discover the
  robot's ROS graph over the network, not loop back locally. Double-check
  this explicitly; it's an easy thing to carry over by copy-pasting a
  sourced environment.
- Confirm `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` matches whatever the
  robot's own onboard stack uses — a mismatch here silently produces "no
  nodes visible," not a helpful error.

## 3. Software deployment

- Deploy `tiago_bci_experiment` to the robot/operator machine the same way
  it's built in the container (`colcon build --symlink-install
  --packages-select tiago_bci_experiment`), against whatever ROS 2
  Humble + Nav2 version the physical robot actually runs. Confirm version
  parity — the simulation container is a specific `alum-25.01` PAL release;
  the physical robot may be on a different one, and Nav2 API/behavior
  (including the exact shape of the #5410 bug) can shift between releases.
- Launch with `use_sim_time:=false` (the default already anticipates this —
  `experiment.launch.py`'s `use_sim_time` argument just needs to be passed
  `false` explicitly on hardware).
- **Do not reuse `mask_yaml_file`/`waypoints_file` defaults as-is** — they
  point at `large_maze_map`'s simulation-generated files. Generate real
  equivalents (§4) and pass them explicitly:
  ```bash
  ros2 launch tiago_bci_experiment experiment.launch.py \
    use_sim_time:=false \
    waypoints_file:=<path to real waypoints yaml> \
    mask_yaml_file:=<path to real keepout mask yaml> \
    map_version:=<a name identifying the real space/map, for the trial-log schema>
  ```

## 4. Map, mask, and config parity — the biggest gap

1. **SLAM the actual physical space** you'll run in, exactly as you would
   for any new Nav2 deployment (drive it around with `slam_toolbox` or
   PAL's own mapping tool, save the resulting map). This replaces
   `large_maze_map.png`/`.yaml` entirely — there is no way to reuse the
   simulated map here, it corresponds to a Gazebo world with no physical
   counterpart.
2. **Physically construct or tape out a corridor matching your chosen
   design** (decision point + two branches, or whatever layout you choose)
   at a width you're prepared to defend — 2.6m was this project's
   simulation-validated number, but re-derive it for the real robot: take
   its actual `robot_radius` (`ros2 param get /local_costmap/local_costmap
   robot_radius` on the physical stack — don't assume it matches sim) plus
   a real-world path-tracking-looseness margin you actually measure (drive
   the corridor manually a few times and log lateral deviation from
   centerline, the same way the sim investigation did).
3. **Generate a new keepout mask against the real map** using
   `mask_generator.py`'s same approach (including
   `bake_inflation_gradient()` for the soft-cost boundary — this was a real
   fix, not sim-specific, and there's no reason to skip it on hardware).
   If you add any real landmark objects for localization, **bake them into
   the map image**, not just the world/environment — the sim investigation's
   costliest bug (pillars visible to the laser but invisible to AMCL's
   likelihood field) was exactly this class of mismatch, and it's just as
   possible to make the same mistake with real furniture/pillars vs. a real
   SLAM map that predates them.
4. **Port the `nav_public_sim.yaml` patches to the physical override.**
   `config/nav_overrides/99_pal_keepout_override.yaml` (deployed to
   `~/.pal/config/` on the robot) currently only wires in the `KeepoutFilter`
   plugin — it does **not** carry any of this session's tuning fixes
   (AMCL `recovery_alpha_fast/slow`, particle/beam counts and likelihood
   range, `general_goal_checker`/`FollowPath` `xy_goal_tolerance`,
   `progress_checker.required_movement_radius`/`movement_time_allowance`,
   laser/obstacle/raytrace min-range clamping for the self-occlusion
   artifact). None of these were re-derived for the physical robot's actual
   sensors/dynamics — start from Nav2/PAL defaults and re-tune against real
   behavior rather than blindly copying the sim's numbers in, since a real
   TIAGo's noise characteristics won't match the Gazebo DiffDrive plugin's.
   The self-occlusion laser artifact specifically (a fixed band of
   near-range returns at both edges of the FOV) is worth checking for on
   the real robot's laser too — if present, it's likely a genuine
   mechanical/mounting artifact, not a sim rendering quirk.
5. **Re-run the reliability investigation's spot-checks, don't assume they
   transfer**: watch AMCL covariance through turns, check for DWB
   `No valid trajectories` / `Collision Ahead` at every turn vertex in both
   directions, and specifically test the goal-tolerance dead-zone failure
   mode (park near a goal and watch for a `cmd_vel` that never zeroes out).

## 5. The costmap-filter blind-spot bug still applies

Nav2 issue #5410 (only the region near the robot's current position gets
keepout coverage repainted) is a `nav2_costmap_2d` behavior, not a
simulation artifact — **it will reproduce on the physical robot.** Run the
same mitigation used in sim:

- Port `container_setup/diagnostics/coverage_sweep.py` to target the real
  map's waypoints, and run it once after every fresh localization,
  **before** any BCI-driven or keyboard-driven trial — same as documented
  in `protocols/how_to_run_a_demo_session.md`.
- Remember its documented limits: coverage only extends roughly one
  local-costmap-window's width past the actual travelled path, not the
  mask's full extent, and initial mask paint is non-deterministic across
  launches (spot-check for still-free points near corridor edges each
  session rather than trusting last session's results).
- This matters more on hardware, not less — a real robot driving into
  unprotected keepout territory is a physical safety event, not a log line.
  Treat the coverage sweep as a mandatory pre-trial step, not an optional
  optimization.

## 6. BCI hardware integration

- `bci_decision_publisher.py` has a `'continuous'` mode mentioned in its
  own docstring (bridging a live EEG classifier stream to
  `/bci_decision`) that was never implemented or tested this session —
  only `interactive` (keyboard) and `automated` (scripted replay) were
  exercised. Before any real EEG hardware is involved, that bridge needs
  to be written and tested against whatever the actual classifier's output
  format/transport is (the module docstring mentions "TCP stream" as a
  placeholder assumption, not a confirmed interface).
- Confirm the real classifier's confidence semantics match what
  `confidence_threshold: 0.65` in the coordinator assumes — this threshold
  was chosen for testing with the mock publisher's arbitrary confidence
  values (0.88/0.92/0.45 in the scripted sequence), not calibrated against
  a real classifier's actual confidence distribution.
- **Do not connect a real subject/EEG hardware without institutional
  approval (Gate G8).** This section is about the software bridge being
  ready when that approval is in place, not a suggestion to proceed without
  it.

## 7. Physical safety checklist

- Dedicated co-pilot holding the physical E-Stop at all times once the
  robot is in autonomous nav mode — this is non-negotiable, not a
  simulation nicety.
- Confirm the arm is locked in `Home` posture (per existing `README.md`)
  before any autonomous motion.
- **Baseline test before the corridor**: a short (~0.5m), clear-space,
  manually-triggered goal first — confirms basic nav function and
  AMCL/odometry sanity before trusting it near any keepout boundary or
  taped-out corridor.
- Walk the intended corridor yourself first and confirm there's nothing in
  it Nav2's costmaps would need to react to that you haven't accounted for
  (this project's obstacle-avoidance and keepout-avoidance are two
  independent systems — real clutter still needs to be genuinely clear or
  genuinely mapped).
- Set a conservative velocity limit for initial physical runs, separate
  from whatever the sim used — sim velocities don't carry physical-risk
  information the way they do in the real world.
- Define a stop condition in advance for "the robot is wedged/stuck" (the
  sim investigation found this state does not self-recover) — know who
  intervenes and how (E-Stop vs. cancel command vs. physically blocking it)
  before you need it live.
- Do not run unattended. Every session in this guide assumes a human is
  present and attentive, matching how the simulation testing itself was
  always supervised.

## 8. Suggested order of operations for the first physical attempt

1. Network/DDS setup (§2), confirmed with a basic `ros2 topic list` showing
   the robot's own topics from the operator machine.
2. SLAM the space, generate map + mask (§4.1–4.3).
3. Deploy the ported/re-tuned nav override (§4.4), launch Nav2 alone (no
   experiment coordinator yet), and re-run the same category of manual
   checks Phase 1–3 of the original test plan did in sim (localization
   quality, short-goal nav, turn behavior) before ever adding the
   coordinator or BCI layer on top.
4. Only once bare Nav2 is trusted on the real map: bring in
   `experiment.launch.py`, run the coverage sweep (§5), then a single
   keyboard-driven trial (`bci_mode:=interactive`) with a human making
   every decision, before ever using `automated` or real BCI input.
5. Expand from there — more trials, both directions, eventually the real
   BCI bridge — the same incremental, evidence-gathering approach the
   simulation phases used, not a jump straight to a full unattended
   automated session.
