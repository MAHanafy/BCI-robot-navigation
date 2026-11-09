# How to Run a Session (Simulation)

Current as of 2026-09-30: `six_corner_maze_map`, multi-decision coordinator,
keyboard or mock-BCI input, multi-hop HOME between trials.

Assumes the container `tiago-128-dev` exists and the workspace is built (see
`../README.md` → "First-time setup"). For the **real robot**, use
`../tiago_bci_experiment/container_setup/hardware/README.md` instead.

All scripts run **on the host** from:
`~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/`

---

## Keyboard session (you make the decisions)

1. Bring everything up (about 1 minute; restarts the container):
   ```bash
   ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/run_six_corner_keyboard.sh
   ```
2. When it prints `=== Ready for keyboard input ===`, copy the
   `docker exec -it ...` command it prints and run it in a terminal
   (a terminator pane works). This opens the decision terminal.
3. Type `s` to start. The robot drives to C1.
4. Wait for `>>> Decision window OPEN -- L/R will register now <<<`, then
   type `l` or `r`. The window stays open until you answer (no timeout in
   keyboard sessions).
5. Repeat at each corner. Correct turns: **L, L, R, R, L, L**.
6. Type `h` after the trial to send the robot back to START. This takes
   about 4 minutes. Wait for `Robot is back at START` before typing `s` again.

| Key | Does |
|---|---|
| `s` | START a trial |
| `l` / `r` | Answer the open decision window |
| `low` | Send a low-confidence LEFT (0.40). It should be rejected. |
| `c` | CANCEL the current trial |
| `h` | HOME: return to START corner by corner |
| `q` | Quit the terminal (the sim keeps running) |

`l`/`r` typed while no window is open prints a warning and is ignored.

---

## Automated session (mock BCI answers)

One trial with the correct answers:
```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/run_six_corner_demo.sh
```

Useful flags:

| Flag | Does |
|---|---|
| `--trials N` | N trials back to back, with HOME between them (about 6 min per trial) |
| `--sequence "RIGHT,LEFT,..."` | Custom answers, one per corner. A wrong entry exercises the dead-end-and-correct path. |
| `--session-id ID` | Name for the CSV (default `SIXCORNER_DEMO`) |
| `--cleanup` | Stop the sim when finished |

A trial with a wrong answer needs the correction too. The mock answers the
reopened window with the next item, so a wrong turn at C1 is
`--sequence "RIGHT,LEFT,LEFT,RIGHT,RIGHT,LEFT,LEFT"` (7 answers).

---

## Where the results go

Each decision writes one CSV row:
```bash
docker exec tiago-128-dev bash -lc 'ls -t /home/user/exchange/tiago_ws/install/tiago_bci_experiment/share/tiago_bci_experiment/logs/ | head -3'
```
The launch logs are in `~/exchange/tiago_ws/` on the host:
`six_corner_gazebo.log` (Gazebo + Nav2) and `six_corner_experiment.log` (coordinator).

To watch a trial live, see `live_observation_guide.md`.

---

## What a trial is

1. START → the robot drives to C1 and settles.
2. The decision window opens. A decision with confidence ≥ 0.65 is accepted;
   anything lower is ignored and the window stays open.
3. Correct → drive to the next corner. Wrong → drive into that corner's dead
   end, settle, and reopen the same corner's decision (`attempt_number` + 1).
4. After C6 is answered correctly → drive to GOAL → `TRIAL_COMPLETE`.
5. Every decision is one CSV row; the final row says `Reached final GOAL`.

A clean trial takes about 110–135 s. Each wrong turn adds about 20–40 s.

---

## Manual bring-up (what the scripts do, for debugging)

Host:
```bash
xhost +local:root && docker restart tiago-128-dev
```
Inside the container (`docker exec -it tiago-128-dev bash`), in every terminal:
```bash
source /opt/pal/alum/setup.bash && source /home/user/exchange/tiago_ws/install/setup.bash
```
Terminal 1: Gazebo + Nav2 + AMCL (about 20 s to come up):
```bash
ros2 launch tiago_128_gazebo tiago_gazebo.launch.py is_public_sim:=True navigation:=True world_name:=six_corner_maze_map
```
Terminal 2: initial pose (the robot spawns at START = map origin):
```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped '{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}'
```
Terminal 2: keepout servers + coordinator (defaults are the six-corner files):
```bash
ros2 launch tiago_bci_experiment experiment.launch.py use_sim_time:=true decision_timeout_sec:=999999.0
```
Check it logged `Keepout mask received`. Then, in Terminal 3, the keyboard:
```bash
ros2 run tiago_bci_experiment bci_decision_publisher --ros-args -p mode:=interactive
```

---

## Gotchas (each one was hit for real)

1. **The container needs X access first.** Its main process is a GUI
   terminal. Run `xhost +local:root` before `docker start`/`restart`, or it
   exits immediately.
2. **START refused?** Look for `START REFUSED` in the coordinator log. It
   means no keepout mask arrived, or the served mask doesn't match
   `mask_yaml_file`. This guard exists because Nav2 will otherwise drive with
   no corridor.
3. **Edited a Python node? Restart it.** Running nodes don't reload. The
   scripts restart the whole container, which covers this.
4. **Don't launch `keepout_servers.launch.py` on its own.** Its defaults
   point at the old T-junction mask. Always go through `experiment.launch.py`.
5. **`pkill -f <name>` can kill your own command** if `<name>` appears in it
   (for example inside `bash -c "..."`). Use a bracket pattern:
   `pkill -f '[e]xperiment_coordinator'`.
6. **Gazebo world names must match exactly.** `world_name:=X` loads
   `pal_gazebo_worlds/worlds/X.world`. A mismatch silently loads an empty
   world. If the laser reads mostly `inf`, check this first
   (`container_setup/diagnostics/laser_visibility_check.py`).
7. **The coverage sweep is for `large_maze_map` only.**
   `diagnostics/coverage_sweep.py` and `run_demo_session.sh` are hardcoded to
   the old large maze. The six-corner maze doesn't need a sweep (15/15 trials
   ran without one).
