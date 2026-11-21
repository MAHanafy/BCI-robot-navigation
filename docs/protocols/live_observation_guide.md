# Live Observation Guide — Watching a Trial in Real Time

*Updated 2026-09-30 for the six-corner maze (state names, keepout gate, log
file names). Works the same on the real robot from a `hardware_shell.sh`
terminal.*

Commands to run in extra terminals (`docker exec -it tiago-128-dev bash`,
then source both `/opt/pal/alum/setup.bash` and
`/home/user/exchange/tiago_ws/install/setup.bash`) alongside a running session, so
you can see what's actually happening while a trial executes rather than
waiting for the CSV row at the end. Grouped by what you're actually trying
to watch for. Every threshold/failure-signature quoted here is one this
project's own testing actually observed, not a generic guess — see
`protocols/phase_test_protocols.md` for the full investigations behind
each one.

---

## A. Experiment flow — the trial's own state machine

```bash
ros2 topic echo /experiment/state
```
**Does:** prints every state-machine transition the coordinator publishes.
Six-corner maze: `IDLE`, `NAVIGATING_TO_DECISION_POINT`,
`SETTLING_AT_DECISION_POINT`, `WAITING_FOR_DECISION:<id>`, `VALIDATING_INPUT`,
`NAVIGATING_WRONG_BRANCH` (wrong turn), `RECENTERING_BEFORE_GOAL`,
`NAVIGATING_TO_GOAL`, `TRIAL_COMPLETE` / `ABORTED`, plus
`RETURNING_TO_START` / `SETTLING_DURING_RETURN` during HOME. (The old
single-decision mazes use `NAVIGATING_TO_P1`, `SETTLING_AT_P1`,
`NAVIGATING_BRANCH`.) For a readable version with reasons, tail the
coordinator log instead (§E).
**Watch for:** the sequence happening in order, with no stuck state. Sitting
in a `NAVIGATING_*` state for minutes with no further message is what a DWB
wedge or a goal-tolerance stall looks like from this topic. The coordinator
aborts any single nav goal after 300 s (`nav_goal_timeout_sec`), so a stall
can no longer hang forever.
**Why:** it's the single cheapest way to know "what phase is the trial in
right now" without reading logs — this is the topic the operator console
and mock BCI node both subscribe to for the same reason.

```bash
ros2 topic echo /experiment/cmd
```
**Does:** prints every operator/BCI-mock command sent to the coordinator
(`START`, `LEFT`, `RIGHT`, `HOME`, `CANCEL`, `RESET`).
**Watch for:** commands actually arriving when you expect them (e.g.
confirming the automated mock BCI really did fire once per window, not
zero or multiple times — this is exactly the class of bug
`bci_decision_publisher.py`'s race condition caused before it was fixed).
**Why:** cross-checks operator/BCI intent against what `/experiment/state`
shows the coordinator actually did with it.

```bash
ros2 topic echo /bci_decision
```
**Does:** prints the raw decision payload (`{"decision": "LEFT",
"confidence": 0.88, "timestamp": ...}`) as published, before the
coordinator's confidence-threshold gating.
**Watch for:** the confidence value specifically — anything below 0.65
should get rejected (stays in `WAITING_FOR_DECISION`) rather than
triggering navigation.
**Why:** distinguishes "the classifier/mock sent a low-confidence decision
and the coordinator correctly ignored it" from "no decision arrived at
all" — both look identical from `/experiment/state` alone (the window
just stays open either way).

---

## B. Localization health

```bash
ros2 topic echo /amcl_pose
```
**Does:** prints AMCL's current best pose estimate with its 6x6 covariance
matrix (row-major; `covariance[0]` = x-variance, `[7]` = y-variance,
`[35]` = yaw-variance).
**Watch for:** `[0]`/`[7]` climbing. This session's own numbers for
context: healthy runs stayed under ~1.0 (typically 0.02–0.9 on the
narrower corridor, 1.65–8.02 on the current wider 2.6m one — still fine);
**18–23 is total localization loss** (confirmed reproducible with the
landmark-pillar/map mismatch bug before it was fixed). A steady climb
across consecutive trials in one long session (without a re-localization)
is itself worth noting even below that threshold — it was observed
trending upward over a multi-trial batch and is not fully root-caused.
**Why:** this is the direct, load-bearing signal behind the trial log's
`localization_warning` field, and localization loss is what let the robot
briefly enter true keepout territory in one early investigation — it's a
safety-relevant number, not just a quality metric.

```bash
ros2 run tf2_ros tf2_echo map base_link
```
**Does:** prints the robot's live map-frame transform (position + rotation)
at whatever rate TF updates.
**Watch for:** a quick sanity check that the robot's actual position
matches where you expect it in the maze (e.g. "is it really at P1 yet") —
faster to eyeball than parsing full pose+covariance messages.
**Why:** convenient during manual/interactive trials when you're deciding
when to send a `LEFT`/`RIGHT` and want a quick position readout without
opening RViz.

**RViz** (visual, not CLI): add a `PoseArray` display on `/particle_cloud`.
**Watch for:** the AMCL particle cloud's spread — a tight cluster means
confident localization, a wide/scattered cloud is the visual precursor to
the covariance spikes above, often visible before the number climbs.
**Why:** this was explicitly flagged during the localization investigation
as "would likely be the fastest way to diagnose divergence" but wasn't
available from the terminal-only side that session — if you have a display
attached, use it.

---

## C. Navigation progress & safety

```bash
ros2 topic echo /navigate_to_pose/_action/feedback
```
**Does:** prints live `NavigateToPose` action feedback: `distance_remaining`,
`navigation_time`, `estimated_time_remaining`, and
**`number_of_recoveries`**.
**Watch for:** `distance_remaining` decreasing steadily (real progress) vs.
flat/oscillating (a stall). `number_of_recoveries` going nonzero mid-leg —
this is exactly the signal the Phase 10 `obstacle_event` CSV field is
built from; a nonzero count means `behavior_server` had to spin/back
up/wait, which is worth knowing about live, not just after the fact.
**Why:** this is Nav2's own ground-truth progress signal — more reliable
than inferring progress from `/experiment/state` alone, which only tells
you a nav goal is in flight, not whether it's actually moving.

```bash
ros2 topic echo /mobile_base_controller/cmd_vel_out
```
**Does:** prints the final velocity command actually being sent to the
base (after the smoother/mux chain — `controller_server` → `/cmd_vel_nav`
→ `velocity_smoother` → `/cmd_vel` → `twist_mux` →
`/mobile_base_controller/cmd_vel` → this topic).
**Watch for:** `linear.x` stuck at `0.0` with a small nonzero `angular.z`
that never resolves — this exact signature was root-caused this session as
a goal-tolerance dead-zone stall (the robot parks just outside the
tolerance boundary and oscillates trying to correct heading forever,
`controller_server` logging `Failed to make progress` the whole time).
**Why:** lets you catch that specific stall live and know immediately
what it is (a tolerance-boundary issue, not a collision) rather than
waiting for a timeout.

```bash
ros2 topic hz /scan_raw
```
**Does:** reports the laser's actual publish rate. **Use `/scan_raw`, not
`/scan`** — confirmed live on this stack (2026-09-09 restart) that `/scan`
has zero publishers; the laser driver (`/base_laser` node) publishes to
`/scan_raw`, and that's also what `local_costmap`'s obstacle layer actually
subscribes to (`ros2 node info /local_costmap/local_costmap`). `/scan`
appears to be an unused/legacy topic name in this particular launch
configuration — don't assume it's the live one without checking
`ros2 topic info /scan --verbose` first.
**Watch for:** it staying steady (observed ~8.3Hz on this stack) with no
gaps.
**Why:** a stalled or gapped laser feed would explain both bad
localization and bad obstacle avoidance simultaneously — cheap thing to
rule out first if either looks wrong.

```bash
ros2 topic echo /scan_raw --once
```
**Does:** dumps one full `LaserScan` message (ranges array + angle
metadata).
**Watch for:** the ranges at the extreme ends of the array (both edges of
the field of view) — this session found a **permanent, angle-locked
artifact of ~40 consecutive beams at each edge reading ~0.09–0.13m**, the
robot's own base geometry clipping the scan, present in every world tested
and only fixed by clamping `laser_min_range`/`obstacle_min_range` to 0.18m.
**Why:** if you're setting up on a new map/world (or physical hardware —
see `protocols/physical_tiago_transfer_guide.md`), this is the specific
thing to check for before trusting AMCL/costmap behavior at all; it
degrades both silently.

---

## D. Keepout enforcement sanity (pre-trial, one-shot — not continuous)

```bash
ros2 topic echo /costmap_filter_info --once
ros2 topic echo /keepout_filter_mask --once
```
**Does:** confirms the filter metadata (`type: 0`, multiplier/base values)
and that the mask itself is actually being published.
**Watch for:** these returning promptly with sane values. If either hangs
with no message, the keepout servers didn't come up. The six-corner mask is
126 × 178 cells at 0.05 m, origin (-1.762, -1.762).
**Why:** a missing mask means Nav2 navigates with zero keepout enforcement,
and Nav2 only logs a warning about it. Since 2026-09-23 the coordinator
checks this itself: it logs `Keepout mask received: ...` at startup and
**refuses START** (`START REFUSED: ...`) until the mask has arrived and
matches `mask_yaml_file`. Both costmaps should also log
`KeepoutFilter: Received filter mask`:

```bash
grep -E "Received filter mask|Keepout mask received|START REFUSED" /home/user/exchange/tiago_ws/six_corner_gazebo.log /home/user/exchange/tiago_ws/six_corner_experiment.log
```

There is no good live CLI command for "is a specific point on the costmap
currently lethal" — the costmap topics (`/global_costmap/costmap`,
`/local_costmap/costmap`) are full `OccupancyGrid` arrays, impractical to
read by eye. For that, use (or adapt)
`container_setup/diagnostics/test_keepout_bypass.py`, the point-sampling
script written for exactly this — it's how the costmap-filter blind-spot
bug (Nav2 issue #5410) was actually confirmed live, not by eyeballing a
topic echo.

---

## E. Tailing the log for known failure signatures

The six-corner scripts write two logs in `/home/user/exchange/tiago_ws/`
(`~/exchange/tiago_ws/` on the host): `six_corner_experiment.log` (the
coordinator) and `six_corner_gazebo.log` (Gazebo + Nav2).

The trial's progress, one readable line per step (this is the command to use
for "see the decisions happen"):
```bash
docker exec tiago-128-dev tail -f /home/user/exchange/tiago_ws/six_corner_experiment.log | grep --line-buffered -E "Transition:|Processing decision|REFUSED|TRIAL_COMPLETE|ABORTED|back at START"
```

Nav2's known failure strings:
```bash
docker exec tiago-128-dev tail -f /home/user/exchange/tiago_ws/six_corner_gazebo.log | grep --line-buffered -E \
  "No valid trajectories|Collision Ahead|Failed to make progress|Failed to transform|Filter mask was not received"
```
**Does:** filters the firehose of Nav2 log lines down to the ones that
actually mean something for this project.
**Watch for:**
- `No valid trajectories out of N!` + `Collision Ahead - Exiting Spin`/
  `Exiting DriveOnHeading` together = a genuine DWB wedge (does not
  self-recover — confirmed repeatedly this session; someone needs to
  cancel/relaunch).
- `Failed to make progress` repeating without the above = likely the
  goal-tolerance dead-zone stall (cross-check with §C's `cmd_vel_out`
  signature).
- `Failed to transform ... in time` = TF timing jitter, seen throughout
  this session; usually transient but worth noting if frequent.
**Why:** these exact strings are what turned "the robot silently isn't
moving" into an actual root cause every time this session hit a stall —
grepping for them live saves re-deriving that diagnosis from scratch.

---

## F. Quick reference

| Question | Command |
|---|---|
| What phase is the trial in? | `ros2 topic echo /experiment/state`, or the `Transition:` tail in §E |
| Why won't START work? | `grep "START REFUSED" .../six_corner_experiment.log` (no keepout mask) |
| Did a decision actually get sent? | `ros2 topic echo /bci_decision` |
| Is localization healthy? | `ros2 topic echo /amcl_pose` (watch `covariance[0]`/`[7]`) |
| Is the robot actually making progress? | `ros2 topic echo /navigate_to_pose/_action/feedback` |
| Is it stuck in a tolerance dead-zone? | `ros2 topic echo /mobile_base_controller/cmd_vel_out` |
| Did Nav2 need a recovery (obstacle event)? | same feedback topic, `number_of_recoveries` field |
| Is the laser/AMCL/keepout stack even alive? | `ros2 node list`, `ros2 topic hz /scan_raw` |
| Is the keepout mask actually loaded? | `ros2 topic echo /keepout_filter_mask --once` |
| Why did it just stall? | `tail -f .../six_corner_gazebo.log \| grep -E "No valid trajectories\|Collision Ahead\|Failed to make progress"` |
