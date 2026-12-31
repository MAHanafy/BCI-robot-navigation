# Data and file locations

Paths starting with `tiago_ws/` are on the lab machine (`~/exchange/tiago_ws`, seen as
`/home/user/exchange/tiago_ws` inside the container).

## Where things are kept

| What | Where | In git? |
|---|---|---|
| Trial log, one row per decision | `tiago_ws/trial_logs/trial_log_HW_*.csv` (before 31 Dec 2026: `tiago_ws/install/tiago_bci_experiment/share/tiago_bci_experiment/logs/`) | no |
| Session recording (laser, poses, commands) | `tiago_ws/hardware_checks/bags/session_<time>_<code>/` | no |
| EEG bridge decisions | `tiago_ws/bci_data/<code>/eegthingy_<time>_events.csv` | no |
| Decoder raw EEG, decisions, console | laptop: `eegthingy-new\recordings\diagnostic-sessions\<time>_online_headless_interactive\` | no |
| Results table for the paper | `tiago_ws/hardware_checks/analysis/results_<time>.csv` and `_table.tex`; copied to the laptop by the Stop launcher | no (git-ignored; share privately) |
| Session logs | `tiago_ws/hw_nav.log`, `hw_experiment.log`, `hw_guard.log`, `hw_bag.log` | no |
| Maps, waypoints, keepout masks | `tiago_ws/src/config/maps/`, `waypoints/`, `keepout_masks/` | yes |

## What a trial log row contains

| Columns | Meaning |
|---|---|
| `session_id`, `participant_id`, `trial_id`, `attempt_number` | which session, participant, trial and retry at this corner |
| `map_version`, `mask_version`, `waypoint_set_version`, `coordinator_software_commit`, `classifier_model_version` | what the trial ran on |
| `decision_point`, `target_direction`, `selected_direction`, `decision_confidence` | the corner, the correct turn, the decision and its confidence |
| `trial_start_time` ... `decision_latency_sec`, `total_trial_duration_sec` | timing |
| `nav_goal_sent_time`, `nav_goal_result_time`, `nav_result` | the drive after the decision |
| `cancel_or_estop_event`, `minimum_boundary_clearance_m`, `localization_warning`, `obstacle_event` | safety measures |
| `notes` | free text, including who decided (decoder or keyboard) |

## What a session recording contains

A ROS 2 bag of transforms, laser scans (`/scan_raw`), the planned path, the pose estimate, wheel
odometry, drive commands (`/lab/cmd_vel`), the coordinator's state and commands, and every
`/bci_decision` message. It is closed cleanly by `hardware_session.sh stop`
(the Stop launcher calls it), and by the next Start if the previous session wasn't stopped.

## Maps and corridor

Each map name (for example `hardware_room_v2_1214`) has a matching set:

| File | Contents |
|---|---|
| `src/config/maps/<name>.yaml`, `.pgm` | the occupancy map |
| `src/config/maps/<name>.posegraph`, `.data` | the localizer's pose graph (what the scan matcher aligns to) |
| `src/config/waypoints/<name>_waypoints.yaml` | START, C1-C6, GOAL and each corner's dead end |
| `src/config/keepout_masks/<name>_keepout_mask.png`, `.yaml` | the virtual corridor |

## What never goes to GitHub

1. EEG recordings, trial CSVs, results tables, and anything that identifies a participant. `.gitignore` blocks
   `bci_data/`, `*.npz`, `*.edf`, `*.bdf`, `*.xdf`, `trial_log_*.csv`, `hardware_checks/analysis/results_*` and the decoder's recordings
   folder, but check `git status` before every commit.
2. Robot recordings (`hardware_checks/bags/`, hundreds of MB). They stay on the lab machine.
3. Results tables (`hardware_checks/analysis/results_*`). They list participant codes and scores, and
   this repository is public, so `.gitignore` blocks them. Share them privately.
4. Participant names. Use codes (`S01`, `S02`, ...) in file and folder names.

## Reporting a problem

Note the time (the laptop clock runs about 6 s ahead of the lab machine), the participant code, the
trial and corner, and the exact message. Then add a dated entry to the
[test log](../protocols/phase_test_protocols.md).
