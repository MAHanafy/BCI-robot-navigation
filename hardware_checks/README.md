# hardware_checks

Scripts and evidence from the tests on the real robot. Run them inside the `tiago-128-dev` container
unless a script says otherwise. The [test log](../docs/protocols/phase_test_protocols.md) says when
and why each one was used.

| Path | What it is |
|---|---|
| `clean_trials.sh` | The 5-clean-trials check that must pass before any participant session |
| `rehearsal.sh` | Full stack against a simulated robot (`up`, `trial ...`, `home`, `down`) |
| `g5_trial.py`, `g5_batch.sh`, `g2_goal.py` | Scripted trials used by the gate tests (G2, G5) |
| `where_am_i.py` | Where the robot is parked on the map, after a robot reboot |
| `tape_points*.yaml`, `start_pose.yaml` | Measured tape corners and START pose the mazes are generated from |
| `robot_domain_id` | Cached robot ROS domain, read by the session scripts (do not delete) |
| `tests/` | Coordinator unit tests, for example `python3 hardware_checks/tests/test_decision_callback.py` |
| `analysis/` | `session_results.py` prints the results table; its `results_*` output is git-ignored |
| `figures/` | Figure scripts and the pictures used in the test log |
| `plancheck/`, `replay/` | Offline planner check and localization replay from recorded sessions |
| `tools/` | One-off investigation scripts (laser misses, corridor intrusions, pose vs transform) |
| `logs/` | Preflight reports and other dated evidence; new preflight reports are written here |

Not in git: `bags/` (session recordings, hundreds of MB) and `analysis/results_*` (participant
results; this repository is public).
