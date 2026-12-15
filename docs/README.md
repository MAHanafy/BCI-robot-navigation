# Documentation index

The project overview is in the top-level [README](../README.md). The user guide for running sessions
is in [`guide/`](guide/README.md).

## User guide

| Page | Use it for |
|---|---|
| [Getting started](guide/getting-started.md) | **Start here:** how it fits together, install, the launchers, a robot day at a glance |
| [Running a robot session](guide/robot-session.md) | Power-on, START, check round, trials, between trials, shutdown |
| [EEG sessions](guide/eeg-session.md) | Cap, signal check, decoder, 60 s imagery check, link test, live trials |
| [Driving and map refresh](guide/driving-and-maps.md) | Putting the robot on the X; map refresh |
| [Keys and menu answers](guide/keys.md) | Every key and menu answer |
| [Troubleshooting and questions](guide/troubleshooting.md) | What each message means and what to do |
| [Data and file locations](guide/data-and-files.md) | Where everything is kept; what never goes to GitHub |
| [Glossary](guide/glossary.md) | Terms |
| [Change history](../CHANGELOG.md) | What changed, by date |

## Running sessions safely

| Document | Use it for |
|---|---|
| [`hardware_session_checklist.md`](hardware_session_checklist.md) | **Every robot session:** roles, e-stop rules, room rules, before / between / after trials |

## Reference

| Document | Use it for |
|---|---|
| [`architecture.md`](architecture.md) | Components, the two networks, decision path, state machine, safety layers |
| [`robot_runbook.md`](robot_runbook.md) | Real-robot design, session script, settings and defaults, all robot-side tools |
| [`package_reference.md`](package_reference.md) | Keepout mechanics, coordinator state machine, directory layout, first-time container setup |
| [`eeg_bci_guide.md`](eeg_bci_guide.md) | EEG bridge behaviour, retry limits, montage, the `mi_bci.py` baseline, data format |
| [`protocols/phase_test_protocols.md`](protocols/phase_test_protocols.md) | **Test log:** every test, result, failure and fix, with dates (newest at the bottom) |
| [`protocols/how_to_run_a_demo_session.md`](protocols/how_to_run_a_demo_session.md) | Simulation (Gazebo) sessions, keyboard and automated |
| [`protocols/live_observation_guide.md`](protocols/live_observation_guide.md) | Watching a run live (simulation) |
| [`protocols/physical_tiago_transfer_guide.md`](protocols/physical_tiago_transfer_guide.md) | Superseded early plan for the real robot; kept for history |
| [`operator_quickstart.md`](operator_quickstart.md) | Moved into the user guide (15 Dec 2026); the page maps old parts to new pages |

## Reports and paper

| Document | Use it for |
|---|---|
| [`supervisor_status_report/TIAGo_Status_Report.md`](supervisor_status_report/TIAGo_Status_Report.md) | Current status for the supervisor |
| [`supervisor_status_report/TIAGo_Status_Report_2026-09-25.md`](supervisor_status_report/TIAGo_Status_Report_2026-09-25.md), `index.html` | 25 Sep report (simulation era), kept as a snapshot |
| [`paper/`](paper/) | Older LaTeX draft (the live paper is on Overleaf); `refs_verification_report.md` and `lit_search_report.md` are still current |

## Collaborators' documents (kept where they are)

| Document | Owner |
|---|---|
| [`../README_MIRepNet.md`](../README_MIRepNet.md) | Mourad: MIRepNet Gazebo simulations |
| [`../tiago_integration/README.md`](../tiago_integration/README.md) | Mourad: MIRepNet ↔ TIAGo integration |

## Where to add things

- A test or robot session: a dated entry at the bottom of the test log.
- A change to how a session runs: the guide page for that step, the checklist, and the runbook if
  commands or defaults change; a line in the change history.
- Status for collaborators: the top-level `README.md`; for the supervisor: the status report.
