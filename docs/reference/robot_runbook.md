# Running the experiment on the real TIAGo, with the robot untouched

## Quick start (after mapping is done)

Step-by-step commands for a whole session from the decoder laptop (no prior knowledge needed):
the [user guide](../guide/README.md) ([Running a robot session](../guide/robot-session.md)).

Robot on, charger **unplugged**, robot parked **exactly on the START X, facing C1**, second
person at the e-stop. Follow `docs/reference/hardware_session_checklist.md` for anything with motion.
On the HOST:
```bash
nmcli connection up tiago-128-Hotspot
```
```bash
HW_MAZE_NAME=hardware_room_v2_1214 PARTICIPANT=PILOT ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh experiment
```
It checks the route to the robot, starts our localization + Nav2 on the chosen map,
seeds the pose at START, prints the localization check (you want `READ: localized well`),
then starts the keepout servers, the coordinator, the laser-alignment guard and a
recording (`hardware_checks/bags/session_*`). `nav` instead of `experiment` = navigation
only; `stop` ends everything of ours (about 40 s). Logs: `tiago_ws/hw_nav.log`,
`hw_experiment.log`, `hw_guard.log`, `hw_bag.log`.

Environment variables (export or prefix):

| Variable | Default | Meaning |
|---|---|---|
| `HW_MAZE_NAME` | `hardware_room_v2` | map + waypoints + mask set (e.g. a refreshed `hardware_room_v2_MMDD`) |
| `PARTICIPANT` | `KEYBOARD_OPERATOR` | tags the trial log and the recording |
| `RECORD` | `1` | `0` = no recording |
| `SEED_POINT` | `START` | where the robot is parked (`GOAL`, `C3`, ...); `SEED_YAW_DEG` if it faces another way |
| `LOCALIZER` | `slam` | `amcl` = the old AMCL localizer |

Current map: **`hardware_room_v2_1214`** (refreshed 14 Dec 2026 from the laptop with `Remap_TIAGo.cmd`; 95 % of its wall cells within 0.10 m of `_1202`; `easy_session.sh start` picks the newest map automatically). Hardware defaults (as of 21 Nov 2026):
- **slam_toolbox scan matching on the map's pose graph, strict profile**: small corrections
  only, large jumps refused, angle search +-6 deg (was +-20; 21 deg jumps after long turns, 21 Nov),
  laser readings under 1.2 m ignored by the localizer
  (`hardware_nav.launch.py localizer_profile:=default` / `localizer_min_range:=0` undo it);
- speed cap 0.25 m/s, 0.6 rad/s while driving, **0.3 rad/s for turns in place**
  (`spin_speed`), laser timestamps shifted -60 ms;
- **gentle starts**: acceleration 0.3 m/s^2 / 0.8 rad/s^2 (was 2.5 / 3.2), because the base
  slips or sticks on the soft floor mat when it starts abruptly (20 Nov);
- **laser odometry** (`laser_odom_node.py`, `odom_source:=laser`, default since 20 Nov): the
  base slips on the mat, so odom->base_footprint comes from scan matching and the bridge drops the
  robot's wheel-odometry transform (`--drop-wheel-odom-tf`); `odom_source:=wheels` reverts;
- **automatic pose recovery** (since 21 Nov, coordinator `auto_relocalize`): when a leg is held or paused
  with alignment below 55%, the robot stays still while `relocalize_here.py` searches +-2.5 m / +-1.5 m /
  +-30 deg around the estimate and re-seeds only on a clear match (>= 85%, 25 points better, no different
  pose within 8 points); then the leg goes on. At most 2 per trial; otherwise the hold times out as before;
- **laser-alignment guard** (`localization_guard.py`, every scan): **PAUSE** (since 21 Nov; was CANCEL) while the robot *moves* if
  >= 75% of the last 4 s score below 50%, or all of the last 2 s below 30%, **or no laser scan
  for 2 s** (logs `NO LASER` every 5 s when stopped); publishes `/lab/alignment`;
- **departure gate** in the coordinator: a trial or return leg starts only if the last 2 s
  of alignment have median >= 60% and none below 40% (held up to 10 s, then aborted);
- HOME returns from the corner behind the robot, turning in place first when needed;
- **the last hop backs up into START** (`return_backup_last`, since 21 Nov): at C1 the robot turns
  to the START heading (facing C1) and reverses about 5.5 m at up to 0.12 m/s, so the laser keeps
  the corridor view and there is no 180 deg turn on the X (that turn, facing the net, let the
  localizer make a 0.26 m / 21 deg wrong correction). The reverse is **steered by the coordinator**
  (10 Hz on the map pose, back onto the START line; Nav2's blind BackUp veered 0.41 m in 2 m on the
  mat). Stops and aborts if it gets 0.35 m beside the line, on the time limit, or with no pose for 3 s;
  CANCEL/PAUSE stop it like any leg. Falls back to driving forward if the robot is more than 0.5 m
  beside the START line;
- wrong-turn back-out and TF-based start pose on.

**Between rounds:** `hardware_checks/clean_trials.sh` checks START read-only after each
return (see "Between trials" in the checklist): 80% or more carries on; 60-79% asks the
operator to drive onto the X and press Enter, then re-seeds; below 60% the round fails.
Never re-seed or relocalize while a run is active.

Everything in this folder runs on **this Ubuntu machine**, inside the
`tiago-128-dev` container. The robot is left exactly as it boots:

- no files copied or edited on it,
- no software changed,
- no modules stopped,
- no commands sent to its own navigation or localization.

## Two networks (2026-11-07)

Only `lab_bridge.py` joins the robot's ROS network (domain 42, over Wi-Fi).
Everything else we run (mapping, Nav2, RViz, the experiment, the keyboard
terminal, teleop) is on a **private network, domain 77**, that exists only
inside this machine. Why: with our whole stack on the robot's network,
discovery traffic with its ~130 programs pushed the Wi-Fi round trip from
~3 ms to ~170 ms. With only the bridge on it, it's ~8 ms.

## The isolated design (why it looks like this)

The first real connection (2026-11-07) found three things that shape this
whole folder:

1. **The robot runs its own navigation and localization**, and we may not
   stop them. Its localization is **wrong in the maze room**: only 13% of
   laser hits land on its map's walls.
2. **The robot's clock is about 50 hours behind real time.** There's no time
   sync on its hotspot.
3. Its costmaps have **no keepout filter**.

So our whole stack runs in a private namespace, **`/lab`**, on a private
position tree and a private clock. `lab_bridge.py` feeds both:

```
 ROBOT (as booted, untouched)               THIS MACHINE (container)
 ────────────────────────────               ─────────────────────────────────────
 /tf (odom, arm, head...)   ─┐
 its own AMCL map->odom ─────┼─ lab_bridge ─▶ /lab/tf   (robot's map->odom DROPPED)
 /tf_static ─────────────────┼─────────────▶ /lab/tf_static
 message timestamps ─────────┘             ─▶ /lab/clock (robot time; our nodes use it)
 /scan_raw, odometry ──────────────────────▶ /lab/amcl, /lab/slam_toolbox, /lab Nav2
 twist_mux ◀── /cmd_vel ◀─ lab_bridge (speed clamp) ◀── /lab/cmd_vel
   joystick (priority 100) always beats navigation (priority 10)
   no command for 0.5 s (Wi-Fi drop, crash) -> base stops
```

Only drive commands cross back to the robot. Our localization never touches
the robot's position tree, and the robot's wrong localization never touches
ours.

**Rule:** while our stack runs, nobody sends goals to the robot's *own*
navigation (from the WebGUI or the robot's RViz). Its controller also feeds
`/cmd_vel`.

## Files

| File | What it is |
|---|---|
| `hardware_session.sh` | **Run on the host.** One command for a whole session: `nav`, `experiment`, `stop` (see Quick start). |
| `hardware_shell.sh` | **Run on the host.** Opens a container shell on the private lab network, with a green `(TIAGO-LAB d77)` prompt. One per terminal pane. |
| `lab_env.sh` | The lab-network settings plus the robot link checks. Sourced by the shell above. (Returns success even when a check fails; scripts that must refuse use `bci_lab_env.sh`.) |
| `bci_lab_env.sh` | Same settings, but refuses (non-zero) unless the lab network is really set up. Usable as BCI Studio's ROS setup script. |
| `lab_bridge.py` | The isolation bridge between the robot (domain 42) and our lab network (domain 77). Started by the launch file. |
| `seed_start_pose.sh` | Seeds our localizer at `SEED_POINT` (default START) and runs the localization check. |
| `localization_check.py` | Read-only: how well the live laser matches the map at the current pose (clutter left out), distance from a waypoint, `READ: localized well` at >= 65%. |
| `align_score.py` | The clutter-robust alignment score used by the guard, the check and the re-localizer (readings on a mapped wall vs. readings passing through one; readings short of a wall are clutter and left out). |
| `localization_guard.py` | The laser-alignment guard (started by `experiment`). |
| `laser_odom.py`, `laser_odom_node.py` | Laser odometry (scan-to-keyframe ICP): the module (also runs offline on a recording) and the live node started by the launch file. |
| `relocalize_here.py` | Searches poses around the current estimate and, with `--apply`, re-seeds our localizer when a clearly better, confident pose exists. Read-only without `--apply`. Exit 1 = no confident pose. |
| `refresh_map.sh` | Map refresh in the same frame: `start [BASE]`, drive, then `save NAME [BASE]` (map, pose graph, waypoints and mask under the new name). |
| `run_bci_bridge.sh` | Starts the EEG websocket bridge against a decoder reached through the laptop's reverse SSH tunnel (`run_bci_bridge.sh S01`). |
| `localization_monitor.py`, `record_tape_points.py` | Older helpers: live once-a-second laser-vs-map monitor while driving by hand; recording where each taped maze point is, using the robot as the measuring tool. |
| `preflight.sh`, `robot_preflight_check.py`, `hardware_env.sh` | **Read-only** robot check from a lab shell; report saved to `tiago_ws/hardware_checks/`. `hardware_env.sh` = PAL's robot-network config, used only by the preflight. |
| `save_lab_map.sh` | Saves a map being built from scratch to `src/config/maps/` (first mapping only; use `refresh_map.sh` afterwards). |
| `../../../launch/hardware_nav.launch.py` | `mode:=slam` (mapping) or `map:=...` (navigation), all under `/lab`. Args include `continue_map`, `spin_speed`, `localizer_profile`, `localizer_min_range`. |

## Every session

### 0. On the HOST: network (about 1 min)
Robot on, then:
```bash
nmcli connection up tiago-128-Hotspot
```
```bash
sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev wlp130s0f0
```
The route resets on reboot or Wi-Fi reconnect, so it's needed each session.
If it says `File exists`, it's already there.

One-time only (already done 2026-11-07):
```bash
sudo ufw allow in on wlp130s0f0 from 10.68.0.1 proto udp
```

### 1. Open connected shells
```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_shell.sh
```
You want a green `(TIAGO-LAB d77)` prompt. That shell is on the **private lab network**: everything you start
there reaches the robot only through `lab_bridge`. A red `NOT READY` prompt prints the reason above it.

### 2. Read-only preflight
```bash
bash /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/preflight.sh
```
(It joins the robot's network for that one command only.)
You want `RESULT: no FAIL items`. "Robot's own navigation is running" and
"robot clock is ~50 h behind" are expected and show as INFO. A FAIL on
**"the robot is being driven right now"** means something is commanding the
base: find it before going on.

One-command session (2 Dec): `container_setup/hardware/easy_session.sh start|status|operator|stop [CODE]|drive [slow]|remap`
starts `hardware_session.sh experiment` on the newest complete `hardware_room_v2*` map, refuses unless
"localized well", opens the operator terminal directly, and on stop also ends the EEG bridge and prints the
results; `drive` opens keyboard driving (starting navigation if needed), `remap` runs a whole map refresh
and saves it as `hardware_room_v2_MMDD`. The laptop's `Robot_Launchers\*.cmd` (Start, Stop, Drive, Remap) call it.
**Don't close the container's terminal window on the lab machine's screen**: it is the container's main
program, so closing it stops the container and the whole session (happened 2 Dec, 23:19).

## Refreshing the map (first session of the day, or after the room changed)

Works over SSH too (e.g. from the decoder laptop: `ssh LAB_USER@<lab machine>` for these commands,
`ssh -t LAB_USER@<lab machine> .../hardware_shell.sh` for the keyboard). The container's main program is
a GUI terminal, so after a reboot someone must be logged in at the lab machine's screen; the scripts then
grant it the display themselves (25 Nov).

Keeps the 8 Nov frame, so waypoints and tape positions stay valid. Room completely still,
robot on the X facing C1:
```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/refresh_map.sh start
```
Drive every corridor both ways by keyboard (`teleop_twist_keyboard` on `/lab/cmd_vel`, 0.15 m/s),
a full slow turn at START and at each corner, and **end back on the X facing C1**. Then:
```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/refresh_map.sh save hardware_room_v2_MMDD
```
Don't keep a refresh made with people moving around (19 Nov: people ended up in the map).
To start a refresh over, put the robot back on the X and run `refresh_map.sh start` again: it always
continues from the base map, so the earlier attempt is discarded (nothing is kept until `save`).
`HOME` (`h`) is accepted only when no trial runs: mid-trial press `c` first, then `h`.
`hardware_session.sh` (start or stop) also closes an open operator terminal (`bci_decision_publisher`).

## Mapping the room from scratch (done 7-8 Nov; historical)

Two people. One drives with the joystick; the other stands at the e-stop.

1. Put the robot on the taped **START** mark, facing the first corridor leg.
   That pose becomes map (0, 0).
2. Start mapping. RViz opens, and Nav2 is **not** started in this mode:
   ```bash
   ros2 launch /home/user/exchange/tiago_ws/src/launch/hardware_nav.launch.py mode:=slam
   ```
3. Drive slowly around the taped area and along the room's walls. Watch the
   map fill in. Revisit START at the end so the map closes the loop.
4. In a second hardware shell, save it:
   ```bash
   bash /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/save_lab_map.sh hardware_room
   ```
5. Ctrl-C the launch.

## Navigating on the saved map (by hand; `hardware_session.sh` does all of this)

Kept for debugging. The map path, speed caps and waypoint/mask files below are the
7-8 Nov originals; today `hardware_session.sh` passes `hardware_room_v2*` files, 0.6 rad/s
and the strict localizer.

```bash
ros2 launch /home/user/exchange/tiago_ws/src/launch/hardware_nav.launch.py map:=/home/user/exchange/tiago_ws/src/config/maps/hardware_room.yaml
```
Top speed is capped at **0.25 m/s** and **1.0 rad/s** by default (`max_speed:=`,
`max_turn:=`; hardware limits 0.5 m/s and 1.0 rad/s). `lab_bridge` clamps again
as a backstop. Don't lower the turn rate below 1.0: at 0.5 rad/s the tight
C4/C5 turns stalled in rehearsal.

Then the experiment, always with `nav_namespace:=lab`. The launch refuses to
start without it, because the goals would otherwise go to the robot's own
navigation:
```bash
ros2 launch tiago_bci_experiment experiment.launch.py nav_namespace:=lab decision_timeout_sec:=999999.0 map_version:=hardware_room waypoints_file:=<hardware waypoints> mask_yaml_file:=<hardware mask>
```
The hardware waypoints and mask come from the mapping session plus the
recorded tape positions; that's the next step. The coordinator **refuses
START** until the keepout mask has actually been received.

## When you're done
Ctrl-C everything on this machine. The robot is in the same state it booted
in; nothing needs restoring. To power down, follow the handbook's shutdown
procedure (Home motion, hold the wrist, On/Off for 1 s). With a session script running,
use `hardware_session.sh stop` instead of Ctrl-C (it closes the recording first).

## Rehearsing without the robot
One command (on the host): `hardware_checks/rehearsal.sh up`, then `rehearsal.sh trial
RIGHT,RIGHT,...` / `rehearsal.sh home`, and always `rehearsal.sh down` at the end. It runs
Gazebo + its own Nav2 on domain 1 as "the robot" and our full stack on domain 77 through
lab_bridge. (The sim map has no pose graph, so the lab side uses AMCL there; turns in place
are not a fair test of localization in rehearsal.) By hand, the same thing is:
```bash
ros2 launch tiago_128_gazebo tiago_gazebo.launch.py is_public_sim:=True navigation:=True world_name:=six_corner_maze_map
```
```bash
ros2 launch /home/user/exchange/tiago_ws/src/launch/hardware_nav.launch.py map:=/opt/pal/alum/share/pal_maps/maps/six_corner_maze_map/map.yaml rehearsal:=true
```
```bash
ros2 launch tiago_bci_experiment experiment.launch.py nav_namespace:=lab
```
