# TIAGo BCI Maze: brain-controlled robot navigation inside a virtual corridor

A PAL TIAGo-128c mobile robot drives through a six-corner maze taped on the
floor. At each corner a person decides **LEFT** or **RIGHT**, first with a
keyboard and eventually with **motor imagery EEG** (imagining a left- or
right-hand movement). There are no physical walls. The tape is only a visual
cue for the person; the robot is kept inside the corridor by a **Nav2 keepout
mask**, a map layer that marks everything outside the corridor as forbidden.

**Research question:** can a software-only corridor safely bound a robot that
is driven by an unreliable decision source such as a BCI?

**Target:** IEEE SoutheastCon 2027 (deadline 30 Dec 2026), a three-participant
feasibility study. The paper is now edited on Overleaf; the copy in [`docs/paper/`](docs/paper/)
is an older draft (references and literature reports there are still current).

**Last updated:** 20 Nov 2026.

**MIRepNet simulations on `mourad-branch`:** see
[README_MIRepNet.md](README_MIRepNet.md) for requirements, file-picker launchers,
step-by-step instructions, the model connection and changes made on this branch.

---

## Contents

1. [Project status](#project-status)
2. [How it works](#how-it-works)
3. [Repository layout](#repository-layout)
4. [Working on the EEG model (start here, collaborators)](#working-on-the-eeg-model)
5. [Running the robot experiment](#running-the-robot-experiment)
6. [Simulation](#simulation)
7. [Data and privacy rules](#data-and-privacy-rules)
8. [How we work together on GitHub](#how-we-work-together-on-github)
9. [Key documents](#key-documents)
10. [Glossary](#glossary)

---

## Project status

The test plan is a sequence of go/no-go **gates**. Each must pass before the
next, riskier one.

| Gate | Question | Status on the real robot |
|---|---|---|
| G0 | Can the lab computer and the robot talk reliably? | ✅ Passed |
| G1 | Does the robot know where it is (standing still and turning)? | ✅ Passed |
| G2 | Can it drive to single goals along the maze? | ✅ Passed (all 7 legs, both directions) |
| G3 | Can it repeat the whole route? | ✅ Covered by G2 + G5 |
| G4 | Is the keepout mask loaded and aligned before anything moves? | 🟡 Mostly (one refusal test still to repeat) |
| G5 | Does the virtual corridor keep the robot inside the tape? | ✅ **10/10 trials, 0 boundary crossings, closest approach 0.41 m** |
| G6 | Does the full experiment work with a human pressing LEFT/RIGHT on a keyboard? | ✅ **3/3 trials** |
| G7 | Does EEG output work as the decision input (offline / pilot)? | ▶️ **In progress**: decoder laptop → SSH tunnel → bridge → robot link re-tested on the robot 2 Dec (fake EEG); live pilot with the cap next |
| G8 | Can participants drive it with live EEG? | ⏳ Planned: 3 participants (IRB in place) |

**Since G5/G6 (19–20 Nov pilots):** in a busy room, localization near START proved
unreliable; on 19 Nov one pilot run touched the tape. Added since: a faster
laser-alignment guard, a departure gate, slower turns in place, a stricter localizer,
same-frame map refreshes and a re-localization step at START after each return.
Agreed rule: **5 clean trials in a row** (`hardware_checks/clean_trials.sh 5`) on the
day before any participant runs. Details: the 19–20 Nov entries in the test log.

**21 Nov:** `clean_trials.sh 5` **passed** (5/5 clean, START 91-96%) after the last return leg was changed
to back up into START and the localizer's angle search was narrowed. **2 Dec:** map refreshed
(`hardware_room_v2_1202`), 1-round check clean, EEG link tested on the robot with fake EEG.
**14 Dec:** map refreshed from the laptop (`hardware_room_v2_1214`); first trial driven by the EEG decoder,
but the amplifier had all 16 channels railed, so the decoder output was frozen and the EEG data is invalid.
The decoder now starts with `--online-headless` (raw EEG recorded as it streams).

**Next milestones**

1. Now: fix the railed channels, pass the 60 s imagery check, then the live pilot with the cap (`docs/operator_quickstart.md` Part 8).
2. Live pilot with a team member wearing the headset (calibration, screen test, 2–3 robot trials).
3. Three participant sessions, once a day's 5-clean-trials check has passed.
4. By ~20 Dec: results, figures and paper submitted (deadline 30 Dec).

Full history of every test, failure and fix: [`docs/protocols/phase_test_protocols.md`](docs/protocols/phase_test_protocols.md).

---

## How it works

```text
 ROBOT (TIAGo, never modified)                LAB WORKSTATION (Docker container, PAL software)
 ─────────────────────────────                ────────────────────────────────────────────────
 laser, wheel odometry, transforms ──┐
 robot clock (~50 h behind) ─────────┼─ lab_bridge ─▶ private ROS network ("/lab"):
 its own localization ───────────────┘  (dropped)      • our map + scan-matching localization
                                                       • Nav2 + keepout mask (the virtual corridor)
 velocity multiplexer ◀── /cmd_vel ◀── lab_bridge ◀──  • experiment coordinator (trial logic + CSV log)
   joystick always overrides                           • laser-alignment safety guard
   base stops if commands stop for 0.5 s               • decision input: keyboard OR mi_bci.py (EEG)
                                                                  ▲
                                         OpenBCI Cyton+Daisy ─────┘ (USB dongle, 16 ch EEG)
```

**Three ideas to know:**

1. **The robot is never modified.** No files copied to it, no software
   changed, no services stopped. Everything runs on the lab workstation; one
   bridge process is the only thing on the robot's network, and the only thing
   sent back is a speed-limited velocity command.
2. **The corridor exists only in software.** The keepout mask is generated
   from tape positions recorded by parking the robot on each taped point.
   Nav2's planner and controller both refuse to cross it.
3. **BCI errors are expected and handled.**
   - A decision below **0.65 confidence** is ignored (the robot does not move; the person tries again).
   - A confident **wrong** decision drives the robot into a short dead end at that corner; it then
     backs out to the corner and the same decision is asked again.

**One trial:** START → C1 → C2 → C3 → C4 → C5 → C6 → GOAL. Correct turns on
the real maze: **R, R, L, L, R, R**. A trial takes about 2.5 min at the
0.25 m/s speed cap, plus about 2 min for the robot to drive itself back to
START.

---

## Repository layout

```text
tiago_ws/                          ← this repository (a ROS 2 workspace)
├── README.md                      ← you are here (project overview, status, how to run)
├── docs/                          ← ★ ALL documentation (index: docs/README.md)
│   ├── robot_runbook.md           ← running on the real robot, session script, defaults
│   ├── hardware_session_checklist.md   ← roles, e-stop rules, before/between/after trials
│   ├── eeg_bci_guide.md           ← EEG session steps, montage, decoder bridge
│   ├── package_reference.md       ← keepout mechanics, coordinator state machine, setup
│   ├── protocols/                 ← test log (phase_test_protocols.md) and how-to guides
│   ├── supervisor_status_report/  ← status report for the supervisor
│   └── paper/                     ← older LaTeX draft (live copy on Overleaf), references, figures
├── src/                           ← the ROS 2 package "tiago_bci_experiment"
│   ├── tiago_bci_experiment/
│   │   ├── bci/                   ← EEG / motor-imagery BCI (mi_bci.py, eeg_ws_bridge.py)
│   │   ├── experiment_coordinator.py   ← trial state machine, decision validation, CSV logging
│   │   ├── bci_decision_publisher.py   ← keyboard decision terminal (and mock BCI)
│   │   ├── generate_hardware_maze.py   ← builds the keepout mask + waypoints from tape points
│   │   └── container_setup/hardware/   ← real-robot tools: bridge, session script, safety guard
│   ├── launch/                    ← hardware_nav.launch.py, experiment.launch.py, ...
│   └── config/                    ← maps, keepout masks, waypoints, Nav2 overrides
└── hardware_checks/               ← robot test scripts and results (trial runner, clean_trials.sh,
                                      rehearsal.sh, unit tests, analysis/, figures/)
```

Not in the repository (see [Data and privacy rules](#data-and-privacy-rules)):
`build/`, `install/`, `log/`, `bci_data/` (EEG), robot recordings (`hardware_checks/bags/`), run logs.

---

## Working on the EEG model

**The decoder used for the experiment is
[eegthingy](https://github.com/Saykhun/eegthingy), and it is the source of
truth for the montage, paradigm and classifier.** Its online decoder
(`classifier/run.py --headless`, or `sbc/lean_online`) broadcasts smoothed
decisions over a websocket;
[`bci/eeg_ws_bridge.py`](src/tiago_bci_experiment/bci/eeg_ws_bridge.py) turns
them into `/bci_decision` messages during the coordinator's decision windows
(see [`docs/eeg_bci_guide.md`](docs/eeg_bci_guide.md)).

The rest of this section describes
[`mi_bci.py`](src/tiago_bci_experiment/bci/mi_bci.py), the earlier
single-file CSP + LDA baseline. It was written for a motor-strip montage that
the experiment no longer uses; keep it only for pipeline tests and comparison.
**You do not need the robot, ROS or Docker to work on either.**

### Setup (any computer, Python 3.10+)

```bash
git clone git@github.com:huntergrieser/tiago-bci-maze.git
```
```bash
cd tiago-bci-maze/src/tiago_bci_experiment/bci
```
```bash
python3 -m pip install numpy scipy brainflow pyyaml
```
```bash
python3 mi_bci.py selftest
```
`selftest` should print `PASS`. It needs no headset (synthetic data).

### Hardware and paradigm

| | |
|---|---|
| Amplifier | OpenBCI **Cyton + Daisy**, 16 channels, 125 Hz, USB dongle |
| Cap | Gel electrodes |
| Montage (eegthingy `config.py`) | Cyton: Cz Pz C3 C4 T5 T6 Fz (ch 8 unused) · Daisy: F7 F8 F3 F4 T3 T4 P3 P4 |
| Paradigm (`mi_bci.py`) | Cued motor imagery: fixation 2 s → arrow + imagine that hand for 4 s → rest 1.5–2.5 s |
| Calibration (`mi_bci.py`) | 2 runs × 40 cues (20 left, 20 right), about 12 min |

### Program modes

| Mode | What it does |
|---|---|
| `check` | 10 s recording; flags railed, flat or noisy channels |
| `calibrate` | Shows the cues full screen and records EEG + markers |
| `train` | Trains the classifier on all calibration runs; prints cross-validated accuracy |
| `screen-test` | Online decisions with feedback, no robot. Gate for robot trials (≥ 65%) |
| `robot` | Listens to the coordinator; in each decision window shows the cue, classifies, sends the decision |
| `selftest` | Synthetic-data check of the whole pipeline |

Add `--board synthetic` to any streaming mode to run without a headset, and
`--headless` to print cues instead of opening a window.

### Current classifier (the baseline)

1. Band-pass 8–30 Hz (Butterworth, order 4, zero phase).
2. Epoch: 0.5–3.5 s after cue onset (3 s × 125 Hz = 375 samples × 16 channels).
3. **CSP** (common spatial patterns), 3 filter pairs → log-variance features.
4. **Shrinkage LDA** → a score.
5. **Platt scaling** of the score, fitted on cross-validated outputs, so the
   confidence is honest. Without it, chance-level data passed the 0.65 gate
   92% of the time; with it, 5–8%.

### How to plug in your own model

The robot side needs only one thing: a message on the ROS topic
`/bci_decision` (type `std_msgs/String`) containing JSON:

```json
{"decision": "LEFT", "confidence": 0.81, "timestamp": 1794260000.123}
```

- `decision`: `"LEFT"` or `"RIGHT"`.
- `confidence`: probability that the decision is correct, from 0.5 to 1.
  **It must be calibrated:** the coordinator ignores anything below 0.65, so an
  overconfident model lets guesses move the robot.
- `timestamp`: Unix time in seconds, on the coordinator's clock. Messages
  missing any field, with a non-finite confidence, or stamped before the
  decision window opened are rejected.

The easiest path is to keep `mi_bci.py` (it already handles the cues, the
board, the robot timing, retries and logging) and swap the classifier class.
A replacement for `CSPLDA` needs:

| Method | Input → output |
|---|---|
| `fit(X, y)` | `X`: trials × 16 channels × 375 samples (band-passed, µV); `y`: 0 = LEFT, 1 = RIGHT |
| `p_right(X)` | same `X` shape → probability of RIGHT for each trial |
| `save(path)` / `load(path)` | store and restore the trained model (one file per subject) |

If your model needs different preprocessing (other bands, longer windows, raw
data), change `epoch_at()` / `BAND` / `WIN` together with it, so training and
online use stay identical. Please keep the Platt scaling step, or provide your
own calibration, and report cross-validated accuracy the same way
(`train` mode) so results are comparable.

### Recorded data format (for offline analysis)

Each run saves `bci_data/<subject>/<mode>_<YYYYmmdd_HHMMSS>.npz`:

| Key | Meaning |
|---|---|
| `data` | BrainFlow array, rows = board channels, columns = samples |
| `eeg_rows` | which rows are the 16 EEG channels (µV) |
| `ts_row` | row with Unix timestamps (same clock as the robot trial CSV) |
| `mk_row` | row with event markers: 3 fixation, 1 LEFT cue, 2 RIGHT cue, 9 imagery end, 11/12/13 robot-window cue (LEFT/RIGHT/free) |
| `fs`, `labels`, `board_id` | sampling rate, channel names, BrainFlow board id |

Plus `<mode>_<time>_events.csv`, one row per cue or decision (target, decoded
direction, confidence, whether it was sent, outcome).

---

## Running the robot experiment

> Every command in order, from the decoder laptop: [`docs/operator_quickstart.md`](docs/operator_quickstart.md).
> Fastest: the laptop's `Robot_Launchers` folder (Drive, Remap, Start, Stop; see its `README.txt`).

> Only in the lab, with two people present (one at the emergency stop), and
> following [`docs/hardware_session_checklist.md`](docs/hardware_session_checklist.md).

Requirements: the lab workstation with the `tiago-128-dev` container (PAL's
`development-tiago-128:alum-25.01` image), the robot powered on with its
charger unplugged, and the workstation joined to the robot's hotspot.

1. **Start our side** (on the workstation host, about 3 min). It checks the
   link, starts localization + Nav2 on the saved map, localizes the robot at
   START, and starts the coordinator and the safety guard:
   ```bash
   ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh experiment
   ```
   You want `READ: localized well`. Prefix `HW_MAZE_NAME=hardware_room_v2_MMDD` for a
   refreshed map and `PARTICIPANT=S01` to tag the logs and recording. The robot must
   sit exactly on the START X facing C1; if it's parked elsewhere, say where:
   `SEED_POINT=GOAL ... experiment`. If unsure, run `hardware_checks/where_am_i.py`.
2. **Open the decision terminal** in a lab shell
   (`container_setup/hardware/hardware_shell.sh`, green `TIAGO-LAB` prompt):
   ```bash
   ros2 run tiago_bci_experiment bci_decision_publisher --ros-args -p mode:=interactive
   ```
   Keys: `s` start · `l`/`r` decide · `c` cancel · `h` return home.
   After each return, re-localize at START (`relocalize_here.py --apply`; see
   "Between trials" in the checklist).
3. **EEG instead of keyboard:** start the decoder on the laptop (MIRepNet in
   `eegthingy-new`), then from the laptop:
   `ssh -t -R 8765:127.0.0.1:8765 LAB_USER@<lab machine> ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/run_bci_bridge.sh S01`.
   Keep the keyboard terminal open: after 3 wrong decisions at one corner the
   operator answers with `l`/`r`.
4. **Stop everything** (about 40 s; nothing on the robot needs restoring):
   ```bash
   ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh stop
   ```

Hardware defaults: map `hardware_room_v2` (or a same-frame refresh), scan-matching
localization (slam_toolbox, strict profile), speed cap 0.25 m/s, 0.6 rad/s while
driving and 0.3 rad/s for turns in place, laser-alignment guard and departure gate on. Full runbook:
[`docs/robot_runbook.md`](docs/robot_runbook.md).

Every decision is logged to
`install/tiago_bci_experiment/share/tiago_bci_experiment/logs/trial_log_*.csv`
(timing, decision, confidence, outcome, minimum distance to the corridor edge).

---

## Simulation

The same stack runs against Gazebo for development without the robot. See
[`docs/protocols/how_to_run_a_demo_session.md`](docs/protocols/how_to_run_a_demo_session.md)
and the first-time container setup in [`docs/package_reference.md`](docs/package_reference.md).

---

## Data and privacy rules

1. **Never commit EEG recordings, trial CSVs or anything that identifies a
   participant.** `.gitignore` blocks `bci_data/`, `*.npz`, `*.edf`, `*.bdf`,
   `*.xdf` and `trial_log_*.csv`, but always check `git status` before a commit.
2. Share participant data only through the storage approved in the IRB protocol
   (e.g. university OneDrive/Box), never by email or GitHub.
3. Use subject codes (`S01`, `S02`, …), never names, in file and folder names.
4. Robot recordings (`hardware_checks/bags/`, hundreds of MB) stay on the lab
   machine.
5. The repository is **private** until the paper is accepted.

---

## How we work together on GitHub

1. **Get the latest** before you start:
   ```bash
   git switch main && git pull
   ```
2. **Work on a branch**, never directly on `main`:
   ```bash
   git switch -c eeg-model
   ```
3. **Save and upload** often:
   ```bash
   git add -A && git commit -m "Short description of the change" && git push -u origin eeg-model
   ```
4. **Open a pull request** to propose merging into `main`:
   ```bash
   gh pr create --fill
   ```
5. The other person reviews it on GitHub and merges it.

Conventions: one topic per branch (`eeg-model`, `analysis-script`,
`paper-results`); before asking for a merge, run `python3 mi_bci.py selftest`
and make sure it prints `PASS`; don't change files under
`container_setup/hardware/` or the coordinator without talking to Hunter
first, since they control the real robot.

---

## Key documents

| Document | What's in it |
|---|---|
| [`docs/README.md`](docs/README.md) | **Index of every document** |
| [`docs/protocols/phase_test_protocols.md`](docs/protocols/phase_test_protocols.md) | Every test, result and bug fix with dates |
| [`docs/supervisor_status_report/TIAGo_Status_Report.md`](docs/supervisor_status_report/TIAGo_Status_Report.md) | Current status summary for the supervisor |
| [`docs/hardware_session_checklist.md`](docs/hardware_session_checklist.md) | Roles, e-stop criteria, before/after session checks (draft) |
| [`docs/paper/main.tex`](docs/paper/main.tex) | Older paper draft; the live version is on Overleaf. References verified in `refs_verification_report.md` |
| [`docs/eeg_bci_guide.md`](docs/eeg_bci_guide.md) | EEG session steps and electrode montage |
| [`docs/robot_runbook.md`](docs/robot_runbook.md) | Real-robot runbook and design |

---

## Glossary

| Term | Meaning |
|---|---|
| **BCI** | Brain–computer interface: turns brain signals into commands |
| **Motor imagery (MI)** | Imagining a movement (here, squeezing the left or right hand) without moving; it changes the 8–30 Hz rhythms over the motor cortex |
| **CSP + LDA** | Common spatial patterns (spatial filters that best separate the two classes) + linear discriminant analysis (the classifier) |
| **Platt scaling** | A small fit that turns classifier scores into honest probabilities |
| **ROS 2 / Nav2** | Robot software framework / its navigation stack (planning, control) |
| **Keepout mask** | An image aligned with the map; Nav2 never plans or drives into its forbidden area |
| **Costmap** | Nav2's grid of where it is safe to drive; the mask is one layer of it |
| **Localization** | The robot estimating where it is on the map from its laser |
| **Coordinator** | Our node that runs a trial: opens decision windows, checks decisions, sends goals, logs |
| **Gate (G0–G8)** | A go/no-go test from the original test plan |
| **Alignment (score)** | Share of laser readings that land on a mapped wall, out of those that land on a wall or pass through one; readings stopped short by clutter are left out |
| **Guard / departure gate** | The guard cancels a trial when alignment stays low while driving; the gate keeps the robot still until alignment is good before each leg |
| **Waypoint / C1–C6** | Named positions: START, the six corners, GOAL, and each corner's dead end (`C1_WRONG`, …) |
