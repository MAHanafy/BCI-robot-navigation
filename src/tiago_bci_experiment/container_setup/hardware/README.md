# Running the experiment on the real TIAGo, with the robot untouched

## Quick start (after mapping is done)

Robot on, charger **unplugged**, robot parked on START, second person at the e-stop.
On the HOST:
```bash
nmcli connection up tiago-128-Hotspot
```
```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh nav
```
It checks the route to the robot, starts our navigation on `hardware_room`,
settles localization at START, and prints the localization check (you want
`READ: localized well`). Use `experiment` instead of `nav` to also start the
coordinator. `stop` ends everything of ours. Logs go to `tiago_ws/hw_nav.log` and
`tiago_ws/hw_experiment.log`.

Hardware defaults (since 2026-11-08, G5 passed 10/10):
- map `hardware_room_v2` (mapped both directions; tape in `tape_points_v2.yaml`),
- **slam_toolbox scan-matching localization** on its pose graph (`LOCALIZER=slam`;
  `LOCALIZER=amcl` for the old AMCL),
- speed cap 0.25 m/s / **0.6 rad/s**, laser timestamps shifted −60 ms,
- `experiment` mode also starts the **laser-alignment guard** (cancels a trial
  if the laser stops matching the map for 3 s).

If the robot isn't on START, say where it is: `SEED_POINT=GOAL ... nav`
(add `SEED_YAW_DEG=-159` if it faces the other way). Details:
protocols/phase_test_protocols.md, "G5 passed".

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
| `hardware_shell.sh` | **Run on the host.** Opens a container shell on the private lab network, with a green `(TIAGO-LAB d77)` prompt. Use one per terminal pane. |
| `lab_env.sh` | The lab-network settings plus the robot link checks. Sourced by the shell above. |
| `preflight.sh` | Runs the read-only robot check from a lab shell. |
| `hardware_env.sh` | Robot-network settings (PAL's own config builder: robot `10.68.0.1`, domain 42, Wi-Fi). Used only by `preflight.sh`; the bridge builds its own config. |
| `robot_preflight_check.py` | **Read-only** check of the robot. It saves a report to `tiago_ws/hardware_checks/`. |
| `lab_bridge.py` | The isolation bridge. Started automatically by the launch file. |
| `save_lab_map.sh` | Saves the map being built to `src/config/maps/` on this machine. |
| `../../../launch/hardware_nav.launch.py` | `mode:=slam` (mapping) or `map:=...` (navigation), all under `/lab`. |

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

## Mapping the room (once; redo only if the room changes)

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

## Navigating on the saved map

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
procedure (Home motion, hold the wrist, On/Off for 1 s).

## Rehearsing without the robot
Gazebo **with its own navigation running** plays the robot:
```bash
ros2 launch tiago_128_gazebo tiago_gazebo.launch.py is_public_sim:=True navigation:=True world_name:=six_corner_maze_map
```
```bash
ros2 launch /home/user/exchange/tiago_ws/src/launch/hardware_nav.launch.py map:=/opt/pal/alum/share/pal_maps/maps/six_corner_maze_map/map.yaml rehearsal:=true
```
```bash
ros2 launch tiago_bci_experiment experiment.launch.py nav_namespace:=lab
```
