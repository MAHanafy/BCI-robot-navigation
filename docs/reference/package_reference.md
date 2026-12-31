# TIAGo Nav2 Virtual-Corridor and BCI Experiment Package

A ROS 2 Humble package that tests whether a Nav2 **keepout mask** can keep a
keyboard- or BCI-driven TIAGo-128c inside a taped floor maze with no physical
walls. It contains the experiment coordinator, the decision-input tools, the
maze generators and the simulation/hardware tooling.

**Status:** see the top-level [`README.md`](../../README.md) (kept current). In
short: the real robot has passed the corridor and keyboard trials (G5, G6), and
the motor-imagery EEG stage (G7/G8) is in progress.

---

## Where to start

| I want to... | Go to |
|---|---|
| Run a trial myself with the keyboard (sim) | `protocols/how_to_run_a_demo_session.md` → "Keyboard session" |
| Run automated trials or a reliability sweep (sim) | `protocols/how_to_run_a_demo_session.md` → "Automated session" |
| Watch what the robot is doing live | `protocols/live_observation_guide.md` |
| Use the real robot | `docs/reference/robot_runbook.md` |
| See every test result and bug fix, with dates | `protocols/phase_test_protocols.md` |
| See the original plan and gates G0–G8 | `../../Tiago Reference Material/TIAGo_Nav2_BCI_Keepout_Test_Plan.md` |

`protocols/physical_tiago_transfer_guide.md` is **superseded**. It describes
copying files onto the robot, which this project no longer does.

---

## The maze

Default maze: `six_corner_maze_map`, built from
`Tiago Reference Material/TIAGo_Six_Corner_Maze_Preview.png`.

| | |
|---|---|
| Room | 250 × 350 in (6.35 × 8.89 m) |
| Corridor | 60 in (1.524 m) clear width |
| Route | START → C1 → C2 → C3 → C4 → C5 → C6 → GOAL |
| Correct turns | L, L, R, R, L, L |
| Wrong turn | The robot drives into that corner's dead end (`<corner>_WRONG`), stops, and the same corner's decision reopens. |

Older mazes (`maze_map` T-junction, `large_maze_map` 4-turn) still work if you
pass their files explicitly; see `protocols/phase_test_protocols.md`.

---

## How the keepout works

Tape on the floor is invisible to the laser. The corridor is enforced in
software instead:

1. A mask image (`config/keepout_masks/*.png`) is aligned with the room map.
   In the PNG, `254` = free, `0` = lethal, and values in between are a baked
   cost ramp near the edges.
2. `filter_mask_server` publishes it on `/keepout_filter_mask`, and
   `costmap_filter_info_server` publishes its metadata on `/costmap_filter_info`.
3. The KeepoutFilter on **both** costmaps reads it. The global costmap stops
   the planner from planning across a boundary; the local costmap stops the
   controller from driving across one.
4. The laser obstacle layers keep working in parallel for real obstacles.

Two lessons from testing:
- **Nav2 does not inflate keepout cells.** Without the baked cost ramp, the
  corridor edge goes straight from free to lethal and the robot clips it on
  turns. That's why the masks carry their own gradient.
- **A missing mask fails silently.** Nav2 will drive with no corridor and only
  log a warning. The coordinator therefore **refuses START** until the mask
  has actually been received and matches `mask_yaml_file`.

---

## Coordinator state machine (six-corner mode)

`experiment_coordinator.py` switches to this multi-decision mode
automatically when the waypoints file has a `corner_sequence`.

```text
[IDLE] --START (only if keepout mask received)-->
[NAVIGATING_TO_DECISION_POINT]  (to C1, C2, ...)
   v
[SETTLING_AT_DECISION_POINT]    (speed < 0.03 m/s for 1.0 s)
   v
[WAITING_FOR_DECISION]          (window open; 15 s default, unlimited in keyboard sessions)
   v
[VALIDATING_INPUT]              (JSON with a finite confidence >= 0.65 and a timestamp after the
                                 window opened, else the window stays open)
   |-- correct, more corners --> NAVIGATING_TO_DECISION_POINT (next corner)
   |-- wrong -----------------> [NAVIGATING_WRONG_BRANCH] -> dead end -> settle
   |                            (hardware, wrong_turn_back_out: drive back to the corner first)
   |                            -> WAITING_FOR_DECISION again (attempt_number + 1)
   |-- correct at last corner --> [NAVIGATING_TO_GOAL] -> [TRIAL_COMPLETE] -> IDLE
         (if that corner had a wrong turn: [RECENTERING_BEFORE_GOAL] first)

Any time:  CANCEL -> [ABORTED]     decision timeout -> [ABORTED] (NO_DECISION, no motion)
From IDLE / TRIAL_COMPLETE / TRIAL_FAILED / ABORTED: HOME -> [RETURNING_TO_START] <-> [SETTLING_DURING_RETURN],
           one corner per hop, starting from the corner behind the robot (nearest segment or
           dead end); turns in place first when a hop needs > 60 deg (return_spin_first);
           hardware: the last hop turns to the START heading and backs up into START (return_backup_last)
Safety:    a single nav goal running > 300 s is aborted (nav_goal_timeout_sec)
           AMCL covariance too high while moving -> [LOCALIZATION_RECOVERY]
           hardware: no leg starts until /lab/alignment is good (departure gate, held up to 10 s,
           then ABORTED "localization not trusted"); the separate guard sends CANCEL when
           alignment stays low while driving
```

Every decision writes a CSV row (timing, latency, confidence, minimum boundary
clearance, localization and obstacle flags) to
`trial_logs/` at the workspace root (set by `experiment.launch.py`, override with `TIAGO_TRIAL_LOGS`; before 31 Dec 2026 it was `install/tiago_bci_experiment/share/tiago_bci_experiment/logs/`).

---

## Directory structure

```text
tiago_ws/src/
├── README.md                          # this file
├── setup.py, package.xml, setup.cfg
├── launch/
│   ├── experiment.launch.py           # keepout servers + coordinator (+ optional mock BCI)
│   ├── keepout_servers.launch.py      # mask + filter-info servers (use via experiment.launch.py)
│   ├── hardware_nav.launch.py         # real robot: SLAM mapping or AMCL + Nav2 on this machine
│   └── simulation_bringup.launch.py   # old helper
├── config/
│   ├── keepout_masks/                 # six_corner_keepout_mask.* is the default
│   ├── maps/
│   ├── waypoints/                     # six_corner_waypoints.yaml is the default
│   └── nav_overrides/                 # old robot-override approach, no longer used
├── protocols/                         # test log, run guide, observation guide
└── tiago_bci_experiment/
    ├── experiment_coordinator.py      # trial state machine + CSV logging
    ├── bci_decision_publisher.py      # keyboard terminal (interactive) and mock BCI (automated)
    ├── keyboard_teleop_input.py       # older operator console (START/LEFT/RIGHT/CANCEL only)
    ├── generate_six_corner_maze.py    # map, mask, waypoints for the six-corner maze
    ├── generate_six_corner_maze_world.py, bake_six_corner_pillars.py
    ├── mask_generator.py, generate_large_maze*.py, ...   # older mazes
    └── container_setup/
        ├── install_container_fixes.sh # one-time fixes for a fresh container
        ├── patches/                   # the tuned nav_public_sim.yaml, patched PAL launch file
        ├── run_six_corner_keyboard.sh # sim: bring everything up for a keyboard session
        ├── run_six_corner_demo.sh     # sim: automated trial(s) with the mock BCI
        ├── diagnostics/               # laser visibility, keepout bypass test, mask figure renderer
        └── hardware/                  # real-robot tooling + runbook
```

Python nodes and launch files are symlinked into `install/`, so edits take
effect without rebuilding. **New** files in `config/` or `launch/` need
`colcon build --symlink-install --packages-select tiago_bci_experiment`
before `ros2 launch <package> ...` can find them.

---

## First-time setup (fresh container only)

On the host:
```bash
xhost +local:root
```
```bash
docker start tiago-128-dev
```
Inside the container:
```bash
bash /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/install_container_fixes.sh
```
```bash
cd /home/user/exchange/tiago_ws && colcon build --symlink-install --packages-select tiago_bci_experiment
```

The fix script is idempotent. It installs `nav2_bringup`, patches a PAL launch
bug that ignored `is_public_sim`, installs the Gazebo worlds and maps, and
installs the tuned nav config (`container_setup/patches/pmb2_2dnav_nav_public_sim.yaml`).
