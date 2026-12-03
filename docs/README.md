# Documentation index

Every document for the TIAGo BCI maze project lives in this folder (moved here 20 Nov 2026).
The project overview, current status and quick "how to run" are in the top-level
[`README.md`](../README.md).

## Running sessions

| Document | Use it for |
|---|---|
| [`operator_quickstart.md`](operator_quickstart.md) | **Start here:** every command in order, from the laptop over SSH: power-on, drive to START, map refresh, check round, EEG link test, live EEG session, shutdown, troubleshooting |
| [`hardware_session_checklist.md`](hardware_session_checklist.md) | **Every robot session:** roles, e-stop rules, room rules, before / between / after trials |
| [`robot_runbook.md`](robot_runbook.md) | Running on the real robot: session script, settings, defaults, map refresh, all robot-side tools |
| [`eeg_bci_guide.md`](eeg_bci_guide.md) | EEG sessions: headset, montage, calibration, decoder laptop and bridge, retry limits |

## Reference

| Document | Use it for |
|---|---|
| [`protocols/phase_test_protocols.md`](protocols/phase_test_protocols.md) | **Test log:** every test, result, failure and fix, with dates (newest at the bottom) |
| [`package_reference.md`](package_reference.md) | How the keepout corridor works, the coordinator state machine, directory layout, first-time container setup |
| [`protocols/how_to_run_a_demo_session.md`](protocols/how_to_run_a_demo_session.md) | Simulation (Gazebo) sessions, keyboard and automated |
| [`protocols/live_observation_guide.md`](protocols/live_observation_guide.md) | Watching a run live (simulation) |
| [`protocols/physical_tiago_transfer_guide.md`](protocols/physical_tiago_transfer_guide.md) | Superseded early plan for the real robot; kept for history |

## Reports and paper

| Document | Use it for |
|---|---|
| [`supervisor_status_report/TIAGo_Status_Report.md`](supervisor_status_report/TIAGo_Status_Report.md) | Current status for the supervisor (20 Nov update at the top) |
| [`supervisor_status_report/TIAGo_Status_Report_2026-09-25.md`](supervisor_status_report/TIAGo_Status_Report_2026-09-25.md), `index.html` | 25 Sep report (simulation era), kept as a snapshot |
| [`paper/`](paper/) | Older LaTeX draft (the live paper is on Overleaf); `refs_verification_report.md` and `lit_search_report.md` are still current |

## Collaborators' documents (kept where they are)

| Document | Owner |
|---|---|
| [`../README_MIRepNet.md`](../README_MIRepNet.md) | Mourad: MIRepNet Gazebo simulations |
| [`../tiago_integration/README.md`](../tiago_integration/README.md) | Mourad: MIRepNet ↔ TIAGo integration |

These stay in place so they don't conflict with Mourad's own branch.

## Where to add things

- A test or robot session: a dated entry at the bottom of the test log.
- A change to how a session runs: the checklist, and the runbook if commands or defaults change.
- Status for collaborators: the top-level `README.md`; for the supervisor: the status report.
