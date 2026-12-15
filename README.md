# TIAGo BCI Maze

Brain-controlled navigation of a real robot inside a corridor that exists only in software.

Status: 15 Dec 2026. Keyboard trials passed on the real robot; the live EEG pilot (gate G7) is in progress.

A PAL TIAGo-128c robot drives through a six-corner maze taped on the floor. At each corner a person
chooses **LEFT** or **RIGHT**, with a keyboard or with **motor-imagery EEG** (imagining a left- or
right-hand movement). There are no physical walls. The robot stays inside the corridor because of a
**Nav2 keepout mask**, a map layer that marks everything outside the tape as forbidden. The robot
itself is never modified: all our software runs on a lab workstation.

[![The keepout mask of the real taped maze: white is drivable, the brown band is a rising cost, dark is forbidden](docs/images/real_maze_keepout.png)](docs/images/real_maze_keepout.png)

The picture shows the keepout mask of the real maze. The correct turns are R, R, L, L, R, R; the red
stubs are the dead ends a wrong decision drives into.

## What you can do with it

- **Run robot sessions from a laptop.** Four double-click launchers start, drive, remap and stop
  everything over SSH. A session refuses to start unless the robot is localized well on the X.
- **Drive the maze by keyboard or by EEG.** The OpenBCI headset feeds the MIRepNet decoder on the
  laptop. Its votes reach the robot through an SSH tunnel and a bridge. The operator keeps a keyboard
  terminal as a backup and takes over after 3 wrong decisions at one corner.
- **Rely on a software corridor.** The planner and controller both refuse to cross the keepout mask.
  A laser-alignment guard pauses the robot when it is unsure where it is, and a departure gate keeps
  it still until it is.
- **Recover from wrong decisions.** A confident wrong decision drives into that corner's dead end.
  The robot backs out, and the same decision is asked again.
- **Get results for the paper.** Every decision is logged to CSV, every session is recorded, and one
  command prints the results table as CSV and LaTeX.
- **Rehearse without the robot.** The same stack runs against a Gazebo simulation.

## User guide

| Page | What it covers |
|---|---|
| [Getting started](docs/guide/getting-started.md) | Install on the laptop and the lab machine, the launchers, a robot day at a glance |
| [Running a robot session](docs/guide/robot-session.md) | Power-on, START, the check round, keyboard trials, between trials, shutting down |
| [EEG sessions](docs/guide/eeg-session.md) | Cap and signal check, the decoder, the 60 s imagery check, the fake-EEG link test, live trials |
| [Driving and map refresh](docs/guide/driving-and-maps.md) | Putting the robot on the X, refreshing the map when the room changed |
| [Safety rules](docs/hardware_session_checklist.md) | Roles, when to press the e-stop, room rules, before / between / after trials |
| [Keys and menu answers](docs/guide/keys.md) | Operator terminal, keyboard driving, remap and decoder menus |
| [Troubleshooting and questions](docs/guide/troubleshooting.md) | What each message means and what to do |
| [Data and file locations](docs/guide/data-and-files.md) | Where logs, recordings, results and maps are kept; what never goes to GitHub |
| [Glossary](docs/guide/glossary.md) | Terms used in the guide and the test log |
| [Change history](CHANGELOG.md) | What changed, by date |

The guide's own index is [docs/guide/README.md](docs/guide/README.md).

## Help

- **On the laptop:** `Robot_Launchers\README.txt` lists the launchers and the usual order.
- **On the lab machine:** `easy_session.sh status` says whether a session is running, for which
  participant code and map, and shows the latest laser alignment and coordinator state.
- **When something looks wrong:** look up the exact message in
  [Troubleshooting and questions](docs/guide/troubleshooting.md). Every test, failure and fix is in
  the [test log](docs/protocols/phase_test_protocols.md), newest at the bottom.

## Install

Two computers take part: the **lab machine** (Ubuntu, runs PAL's `tiago-128-dev` Docker container and
joins the robot's Wi-Fi hotspot) and the **decoder laptop** (Windows, runs the EEG decoder and the
launchers). The laptop needs the `tiago-bci-maze` and `eegthingy-new` repositories, `uv`, and an
SSH key login to the lab machine. Step by step: [Getting started](docs/guide/getting-started.md#install).

## License and citation

No license has been chosen yet, and the repository stays private until the paper is accepted. Please
don't redistribute the code or data. The paper (IEEE SoutheastCon 2027) is in preparation; a citation
will be added here when it is published. The copy in [`docs/paper/`](docs/paper/) is an older draft;
the live version is on Overleaf.

## For maintainers

### Repository layout

```text
tiago_ws/                          ROS 2 workspace (this repository)
├── README.md, CHANGELOG.md
├── Robot_Launchers/               Windows launchers: Start, Stop, Drive, Remap (+ README.txt)
├── docs/
│   ├── guide/                     user guide
│   ├── images/                    pictures used by the docs
│   ├── architecture.md            components, networks, decision path, safety layers
│   ├── robot_runbook.md           real-robot design, defaults, every robot-side tool
│   ├── package_reference.md       keepout mechanics, coordinator state machine, first-time setup
│   ├── eeg_bci_guide.md           decoder bridge, retry limits, electrode montage, mi_bci.py baseline
│   ├── hardware_session_checklist.md   safety rules (draft for the supervisor)
│   ├── protocols/                 test log and simulation guides
│   ├── supervisor_status_report/  status report for the supervisor
│   └── paper/                     older LaTeX draft, references, literature reports
├── src/                           ROS 2 package tiago_bci_experiment
│   ├── tiago_bci_experiment/      coordinator, decision terminal, maze generators, bci/
│   │   └── container_setup/hardware/   bridge, session scripts, guard, localization tools
│   ├── launch/                    hardware_nav.launch.py, experiment.launch.py, ...
│   └── config/                    maps, keepout masks, waypoints
├── hardware_checks/               robot test scripts, clean_trials.sh, rehearsal.sh, unit tests,
│                                  analysis/ (session_results.py), figures/
├── tiago_integration/, tests/     Mourad's MIRepNet simulation integration and its tests
└── Start_TIAGo_*.cmd              Mourad's MIRepNet simulation launchers (see README_MIRepNet.md)
```

Not in the repository: `build/`, `install/`, `log/`, `bci_data/` (EEG), robot recordings
(`hardware_checks/bags/`), trial CSVs and run logs. See
[Data and file locations](docs/guide/data-and-files.md).

### Run from source

Inside the container (`docker exec -it tiago-128-dev bash`), once per fresh container:

```bash
bash /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/install_container_fixes.sh
```

```bash
cd /home/user/exchange/tiago_ws && colcon build --symlink-install --packages-select tiago_bci_experiment
```

Python nodes and launch files are symlinked, so edits take effect without rebuilding. New files in
`config/` or `launch/` need the build again. Details:
[package_reference.md](docs/package_reference.md#first-time-setup-fresh-container-only).

### Command line

Everything the launchers do is available from a shell on the lab machine (or over SSH):

```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/easy_session.sh start|status|operator|stop [CODE]
```

```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/easy_session.sh drive [slow]
```

```bash
~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/easy_session.sh remap
```

`MAP=hardware_room_v2_MMDD` before `start` overrides the newest-map choice. The lower-level
`hardware_session.sh nav|experiment|stop`, its environment variables (`HW_MAZE_NAME`, `PARTICIPANT`,
`SEED_POINT`, `RECORD`, `LOCALIZER`) and every robot-side tool are described in the
[robot runbook](docs/robot_runbook.md).

### Automated checks

| Check | Command | Needs |
|---|---|---|
| Coordinator unit tests | `python3 hardware_checks/test_decision_callback.py`, `test_backup_start.py`, `test_auto_relocalize.py` | container |
| BCI baseline self-test | `python3 src/tiago_bci_experiment/bci/mi_bci.py selftest` (prints `PASS`) | any Python 3.10+ |
| Rehearsal with a simulated robot | `hardware_checks/rehearsal.sh up`, then `trial RIGHT,LEFT,...`, `home`, and always `down` | container, no robot |
| 5 clean trials on the robot | `AUTO=1 hardware_checks/clean_trials.sh 5` (prints `PASS`) | robot, two people |
| MIRepNet simulation integration | `python3 -m pytest tests/` | see README_MIRepNet.md |

`clean_trials.sh 5` must pass on any day before a participant session.

### Plug in your own decoder

The robot side reads one ROS topic, `/bci_decision` (`std_msgs/String`), carrying JSON:

```json
{"decision": "LEFT", "confidence": 0.81, "timestamp": 1794260000.123}
```

`confidence` must be a calibrated probability (the coordinator ignores anything below 0.65), and
`timestamp` must be Unix time after the decision window opened. The websocket bridge
(`bci/eeg_ws_bridge.py`) already does this for eegthingy-style decoders; see the
[EEG guide](docs/eeg_bci_guide.md).

### Reference documents

| Document | What's in it |
|---|---|
| [docs/README.md](docs/README.md) | Index of every document |
| [Architecture](docs/architecture.md) | Components, the two networks, decision path, state machine, safety layers |
| [Test log](docs/protocols/phase_test_protocols.md) | Every test, result and fix, with dates |
| [Robot runbook](docs/robot_runbook.md) | Isolated two-network design, defaults, map refresh, robot-side files |
| [Package reference](docs/package_reference.md) | Keepout mechanics, coordinator state machine, directory layout |
| [EEG guide](docs/eeg_bci_guide.md) | Bridge behaviour, retry limits, montage, `mi_bci.py` baseline |
| [Status report](docs/supervisor_status_report/TIAGo_Status_Report.md) | Summary for the supervisor |
| [README_MIRepNet.md](README_MIRepNet.md) | Mourad's MIRepNet Gazebo simulations |

### Working together on GitHub

Work on a branch, never on `main`; open a pull request and let the other person merge it. Don't change
files under `container_setup/hardware/` or the coordinator without talking to Hunter first: they
control the real robot. Before a commit, check `git status` for EEG files or trial CSVs; `.gitignore`
blocks the usual ones, but not every name.
