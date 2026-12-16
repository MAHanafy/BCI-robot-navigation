# Getting started

## How it fits together

```text
 ROBOT (TIAGo, never modified)              LAB MACHINE (Docker container tiago-128-dev)
 laser, odometry, transforms ──┐
 robot clock (~50 h behind) ───┼─ lab_bridge ─▶ private lab network (ROS domain 77, "/lab"):
 its own localization ─────────┘  (dropped)      • our map + scan-matching localization
                                                 • Nav2 + keepout mask (the virtual corridor)
 velocity mux ◀── /cmd_vel ◀── lab_bridge ◀───── • experiment coordinator (trial logic, CSV log)
   joystick always wins                          • laser-alignment guard
   base stops if commands stop for 0.5 s         • decision input: keyboard terminal or EEG bridge
                                                                          ▲
 DECODER LAPTOP (Windows)                                                 │ SSH tunnel, port 8765
 OpenBCI Cyton+Daisy (16 ch) ──▶ MIRepNet decoder (eegthingy-new) ────────┘
```

- **The robot is never modified.** No files are copied to it and none of its software is stopped.
  Only `lab_bridge` joins the robot's network, and the only thing it sends back is a speed-limited
  drive command.
- **The corridor exists only in software.** Nav2's planner and controller both refuse to cross the
  keepout mask.
- **BCI errors are expected.** The decoder abstains below its 0.85 confidence floor, and the
  coordinator ignores anything below 0.65. A confident wrong decision drives into the corner's dead
  end; the robot backs out and the same decision is asked again.

One trial is START → C1 → C2 → C3 → C4 → C5 → C6 → GOAL, with correct turns **R, R, L, L, R, R**.
It takes about 2.5 min at the 0.25 m/s speed cap, plus about 2 min for the robot to drive itself
back to START.

## Install

### The decoder laptop (Windows), once

1. Install **GitHub Desktop** and clone `MAHanafy/BCI-robot-navigation` and the decoder repository
   `eegthingy-new` (private; ask the maintainers for access) into `Documents\GitHub\`. The launchers expect the decoder there; set the environment variable
   `EEG_DIR` if it is elsewhere.
2. Install **uv** (the decoder runs with `uv run`, which needs Python 3.12 and installs the
   decoder's packages on first use).
3. Install the **OpenBCI GUI**, used for the signal check before every EEG session.
4. Set up an **SSH key login** to the lab machine, and tell the launchers about it once:
   `setx LAB_USER <user name>` and `setx LAB_HOST <address>`. The docs write this login as
   `LAB_USER@LAB_HOST`; replace it with yours. Test it in PowerShell. It must print `ok`
   without asking for a password:
   ```powershell
   ssh -o BatchMode=yes LAB_USER@LAB_HOST echo ok
   ```
5. Optional: **Windows Terminal**. With it, the Start launcher opens one window with three panes;
   without it, three separate windows.

### The lab machine (Ubuntu), once

1. PAL's development image `development-tiago-128:alum-25.01` with a container named
   `tiago-128-dev`, and this repository at `~/exchange/tiago_ws` (seen as `/home/user/exchange/tiago_ws`
   inside the container).
2. A saved Wi-Fi connection `tiago-128-Hotspot` for the robot's hotspot, and the firewall rule
   (already done 7 Nov 2026):
   ```bash
   sudo ufw allow in on wlp130s0f0 from 10.68.0.1 proto udp
   ```
3. The container fixes and the build: see
   [Run from source](../../README.md#run-from-source) in the README.

After every restart of the lab machine, **someone must log in at its own screen once**. The
container's main program is a terminal window that needs a desktop session.

## The launchers

In the `Robot_Launchers` folder of the laptop's copy of this repository (pull in GitHub Desktop
first). Each one connects to the lab machine over SSH.

| Launcher | When | What it does |
|---|---|---|
| `Drive_TIAGo_Keyboard.cmd` | Robot not on the X | Keyboard driving; starts the robot link first if no session runs |
| `Remap_TIAGo.cmd` | Furniture moved | Map refresh by keyboard, then save as `hardware_room_v2_MMDD` |
| `Start_TIAGo_Robot.cmd` | Every session | Session on the newest map, then three panes: A Decoder, B Bridge, C Operator |
| `Stop_TIAGo_Robot.cmd` | End of session | Stops everything, prints the results table, copies the results files to the laptop |

Details: [Running a robot session](robot-session.md), [Driving and map refresh](driving-and-maps.md).

## A robot day at a glance

| Step | Time | Page |
|---|---|---|
| Power on the robot, join the hotspot | 5 min | [Running a robot session](robot-session.md#power-and-network) |
| Drive the robot onto the X, facing C1 | 5 min | [Driving and map refresh](driving-and-maps.md#drive-the-robot-onto-the-x) |
| Refresh the map (first session of the day, or furniture moved) | 15 min | [Driving and map refresh](driving-and-maps.md#refresh-the-map) |
| Start the session and check localization | 3 min | [Running a robot session](robot-session.md#start-a-session) |
| 5 clean trials in a row (before any participant) | 50 min | [Running a robot session](robot-session.md#check-round) |
| Cap, signal check, decoder, 60 s imagery check | 25 min | [EEG sessions](eeg-session.md) |
| Trials | 5 min each | [Running a robot session](robot-session.md#run-trials) |
| Stop and copy the results | 1 min | [Running a robot session](robot-session.md#end-of-session) |

Two people at least: the **safety observer** beside the maze with the e-stop, and the **operator**
at the laptop. See the [safety rules](../reference/hardware_session_checklist.md).

## Getting help

- Look up the exact message in [Troubleshooting and questions](troubleshooting.md).
- `easy_session.sh status` on the lab machine says whether a session runs and how well the robot is
  localized.
- Every past problem and its fix is in the [test log](../protocols/phase_test_protocols.md).

## Next steps

- **Operator:** [Running a robot session](robot-session.md), then [EEG sessions](eeg-session.md).
- **Safety observer:** [Safety rules](../reference/hardware_session_checklist.md).
- **Working on the decoder or the robot code:** [For maintainers](../../README.md#for-maintainers) in
  the README.
