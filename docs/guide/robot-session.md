# Running a robot session

Everything here runs from the Windows decoder laptop, in PowerShell or with the launchers. Only in the
lab, with two people present and the [safety rules](../reference/hardware_session_checklist.md) followed.

| Name used below | What it is |
|---|---|
| **lab machine** | Ubuntu workstation `LAB_USER@LAB_HOST`; runs the `tiago-128-dev` container |
| **green shell** | a lab shell on the private lab network, prompt `(TIAGO-LAB d77)` |
| **the X** | START, taped on the floor. The robot parks there **facing C1** |
| **window 1 / 2** | PowerShell windows on the laptop |

## Power and network

1. **Robot:** charger unplugged, power on (robot handbook), wait about 2 min until it has booted. Its
   hotspot `tiago-128-Hotspot` comes up by itself.
2. **Lab machine:** if it was restarted, log in at its own screen once.
3. **Window 1:** join the lab machine to the robot's hotspot (harmless if already joined):
   ```powershell
   ssh LAB_USER@LAB_HOST "nmcli connection up tiago-128-Hotspot"
   ```
4. Only if a script later says **"Route to the robot is missing"**: at the lab machine, type yourself
   (needs the sudo password):
   ```bash
   sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev wlp130s0f0
   ```

No Bluetooth audio on the lab machine: its Wi-Fi and Bluetooth share one chip, and a speaker cost half
the laser scans on 20 Nov.

## Start a session

The robot must sit **exactly on the X, facing C1**. If it doesn't, see
[Drive the robot onto the X](driving-and-maps.md#drive-the-robot-onto-the-x) first.

### With the launcher

1. Double-click **`Start_TIAGo_Robot.cmd`**.
2. Type the participant code (Enter = `PILOT`) and answer whether to restart the robot session.
3. It starts the session on the newest complete map and shows the localization lines. It stops with
   **`NOT READY`** if the robot isn't localized well.
4. It opens three panes: **A Decoder**, **B Bridge** and **C Operator**. For keyboard-only trials,
   ignore A and B and use C. For EEG, see [EEG sessions](eeg-session.md).

The launcher window ends with "Press any key to continue": that only closes the launcher; the panes
stay.

### By hand

1. **Window 1** (the robot doesn't move):
   ```powershell
   ssh -t LAB_USER@LAB_HOST "HW_MAZE_NAME=hardware_room_v2_1214 PARTICIPANT=PILOT ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh experiment"
   ```
   Use the newest map name and the participant code (`PILOT`, `S01`, ...).
2. **Window 2, operator terminal:**
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/easy_session.sh operator"
   ```

### Read the localization lines

| Line | Good |
|---|---|
| `READ:` | `localized well -- laser lines up with the map` |
| `laser vs map, clutter left out:` | 80 % or more |
| `vs START:` | within about 0.25 m and a few degrees, and it matches what you see |
| last lines | `ok: coordinator up`, `ok: ... guard running`, `ok: recording session ...`, `=== Ready ===` |

If `READ` is not "localized well": stop the session, put the robot exactly on the X and start again.
If the furniture moved, [refresh the map](driving-and-maps.md#refresh-the-map) first.

Restarting a session closes any open operator terminal. Open it again afterwards.

## Check round

The robot drives a scripted trial on its own, including planned wrong turns it backs out of, returns
home and backs the last leg from C1 into START. Stay by the robot.

1. **Window 1:**
   ```powershell
   ssh -t LAB_USER@LAB_HOST "AUTO=1 ~/exchange/tiago_ws/hardware_checks/clean_trials.sh 1"
   ```
   Use `5` instead of `1` for the full check. **No participant session on a day `clean_trials.sh 5`
   hasn't printed `PASS`.**
2. Read the table:

   | Column | Good |
   |---|---|
   | `return` | `HOME_REACHED` |
   | `guard` / `paused` / `held` / `reloc` | 0 (non-zero is allowed if the verdict says `recovered`) |
   | `recov` | 0 |
   | `at_start` | `ok_80%` or more |
   | `closest to tape` | robot centre 0.35 m or more (`no drift`) |
   | `verdict` / last line | `clean` / `PASS` |

## Run trials

In pane C (the operator terminal):

1. `s` + Enter starts a trial. The robot drives to C1 and stops.
2. At each corner, answer `l` or `r` + Enter (or let the EEG bridge answer, see
   [EEG sessions](eeg-session.md)). A wrong answer drives into the dead end; the robot backs out and
   asks again.
3. After `TRIAL_COMPLETE`, `h` + Enter returns the robot home. It turns in place at each corner and
   backs the last leg into START.
4. To stop a trial early: `c` + Enter, **then** `h` + Enter. HOME is ignored while a trial runs.

All keys: [Keys and menu answers](keys.md).

## Between trials

1. Wait until the operator terminal shows the coordinator back in `IDLE` (about 3 min).
2. Check localization at START (5 s, read-only) in a green shell:
   ```bash
   python3 /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/relocalize_here.py
   ```

   | `current pose` | Then |
   |---|---|
   | 80 % or more | go on (a few cm off the X is fine) |
   | 60-79 % | drive the robot onto the X facing C1, then re-seed (below) |
   | below 60 % | note a failed return, drive onto the X, re-seed |

   Re-seed (never while a trial or return is running); it must print `READ: localized well`:
   ```bash
   HW_MAZE_NAME=hardware_room_v2_1214 bash /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/seed_start_pose.sh
   ```
3. The observer confirms the robot is on the X, facing C1, and nobody is inside the rope.

## End of session

1. `Ctrl+C` in the panes (or windows) you opened.
2. Double-click **`Stop_TIAGo_Robot.cmd`**. It stops the bridge and everything of ours, prints the
   results table for the code, and copies `results_<time>.csv` and `results_<time>_table.tex` into the
   laptop's `hardware_checks\analysis` folder. They are git-ignored because the repository is public:
   share them privately, never commit them.

   By hand, the same thing:
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/easy_session.sh stop PILOT"
   ```
3. Robot: power down per the handbook (Home motion, hold the wrist, On/Off for 1 s), charger back on.

Nothing on the robot needs restoring; it was never changed.

**Don't close the terminal window on the lab machine's own screen.** It is the container's main
program; closing it ends the whole session.
