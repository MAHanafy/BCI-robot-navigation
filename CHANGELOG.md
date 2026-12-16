# Change history

Newest first. Every entry is described in full, with test results, in the
[test log](docs/protocols/phase_test_protocols.md).

## 15 December 2026

New documentation layout. A user guide in `docs/guide/` (getting started, robot sessions, EEG sessions,
driving and map refresh, keys, troubleshooting, data and files, glossary), an architecture page, this
change history, and a shorter README. The operator quick start was split into the guide pages.

Public repository tidy-up. Results tables (`hardware_checks/analysis/results_*`) are now git-ignored
because the repository is public; the Stop launcher still copies them to the laptop but no longer says
to commit them. Reference documents moved to `docs/reference/`, status reports to `docs/reports/`.
`hardware_checks/` split into `tests/`, `tools/`, `figures/` and `logs/` (new preflight reports go to
`logs/`), with its own README. `navigation.rviz` moved to `src/config/rviz/`. The components diagram
in the architecture page now reads top to bottom.

## 14 December 2026

First EEG-driven trial. Map refreshed from the laptop (`hardware_room_v2_1214`). The first trial with
the MIRepNet decoder ran, but the amplifier had all 16 channels railed, so the decoder output was
frozen and every EEG result that day is invalid.

Decoder recorder on. The Start launcher now runs the decoder with `--online-headless`, which saves raw
EEG, decisions and the console as they happen.

Signal check rule. Before the decoder starts, the OpenBCI GUI must show railed % near 0 and blinks on
the frontal channels, and is then closed.

## 2-3 December 2026

Launchers. One command (`easy_session.sh`) starts a session on the newest map, refuses unless the robot
is localized well, and opens the operator terminal. The laptop's `Robot_Launchers` folder has Start,
Stop, Drive and Remap; Stop copies the results files to the laptop.

Map refresh and EEG link test. Map `hardware_room_v2_1202`; a check round was clean. The EEG link was
tested on the robot with fake EEG: the decoder abstained, as it should below its confidence floor.

Bridge fixes. The EEG bridge retries on any websocket handshake error, and only one bridge can run at a
time.

## 21 November 2026

Five clean trials. `clean_trials.sh 5` passed (5 of 5 clean, START 91-96 %).

Reverse into START. The last return leg now backs up from C1 into START, steered by the coordinator, so
there is no 180° turn on the X.

Automatic pose recovery. When a leg is held with poor alignment, the robot stands still, searches nearby
poses with the laser, and re-seeds only on a clear match.

Guard pauses instead of cancelling, and only while the robot moves. Narrower localizer angle search.

## 20 November 2026

Laser odometry. The base slips on the floor mat, so odometry now comes from laser scan matching instead
of the wheels. Gentler acceleration.

Pause on Wi-Fi gaps. A leg pauses when laser data stops and resumes by itself when it returns.

Re-localization at START after each return (`relocalize_here.py`), a stricter localizer profile, and a
map refresh (`hardware_room_v2_1120`). The decoder laptop was connected to the lab machine through an SSH
tunnel for the first time.

All documentation moved into `docs/`.

## 19 November 2026

Busy-room localization. In a pilot with people moving around, localization near START was unreliable,
and one run touched the tape. Added a clutter-robust laser-alignment score, the departure gate, slower
turns in place, same-frame map refreshes, and the rule of 5 clean trials before any participant.

Retry limits for BCI decisions: a fresh vote is required after a mistake, and the operator answers after
3 wrong decisions at one corner.

## 13 November 2026

eegthingy integration reviewed: the websocket bridge forwards the decoder's 4-of-5 vote during decision
windows.

## 9 November 2026

Keyboard trials on the real robot passed (G6, 3 of 3). The first motor-imagery pipeline (`mi_bci.py`,
CSP + LDA with calibrated confidence) was built and tested on synthetic data.

## 8 November 2026

Corridor trials on the real robot passed (G5, 10 of 10, no boundary crossing, closest approach 0.41 m).
First full autonomous maze run (G1, G2).

## 7 November 2026

First connection to the real robot, read-only. The robot's own localization was wrong in the maze room
and its clock was 50 h behind, so the isolated design was built: a private lab network, one bridge, and
our own localization and clock. The Wi-Fi flooded with our discovery traffic until the stack moved to a
second network. The room was mapped, the taped maze recorded, and the hardware keepout mask generated.

## September 2026

Simulation. The six-corner maze in Gazebo with the keepout mask, the coordinator for multiple decisions,
wrong turns with dead ends, the trial-log schema, the mock BCI, and the hardware topology rehearsed in
simulation. A keepout bypass bug was found and gated: the coordinator refuses START until the mask is
received.

Before that: development container, baseline navigation, waypoint recording and the first keepout
masks in simulation (gates G0-G4).
