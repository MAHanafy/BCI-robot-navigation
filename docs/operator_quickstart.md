# Operator quick start: a whole robot + EEG session, step by step

Written 2 Dec 2026 from the session that refreshed the map and tested the EEG link. Everything here is
run **from the Windows decoder laptop over SSH**, in PowerShell; nothing needs Claude. The robot itself is
never changed: our software runs on the lab machine and reaches the robot only through `lab_bridge`.

Safety rules for anything that moves: [`hardware_session_checklist.md`](hardware_session_checklist.md).
Background and every option: [`robot_runbook.md`](robot_runbook.md), [`eeg_bci_guide.md`](eeg_bci_guide.md).

| Name used below | What it is |
|---|---|
| **lab machine** | Ubuntu workstation `LAB_USER@LAB_HOST`; runs the `tiago-128-dev` container |
| **laptop** | Windows decoder laptop (user `LAPTOP_USER`), SSH key login to the lab machine already set up |
| **window A / B / C** | three PowerShell windows on the laptop (decoder / tunnel + bridge / operator keyboard) |
| **window 1 / 2** | PowerShell windows used before the EEG part (session scripts / keyboard driving) |
| **green shell** | the lab shell on the private lab network, prompt `(TIAGO-LAB d77)` |
| **the X** | START, taped on the floor; park there **facing C1** |

`HW=~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware` is written out in full in
every command so each one can be copied as is.

---

## Fast way: double-click launchers (since 2 Dec 2026)

All in the laptop's `Documents\GitHub\tiago-bci-maze\Robot_Launchers` folder (pull first in GitHub Desktop;
`README.txt` there lists them). Usual order:

0. **`Drive_TIAGo_Keyboard.cmd`**: keyboard driving to put the robot on the X facing C1 (`i` `,` `j` `l` `k`,
   Ctrl+C to finish). Starts the robot link (navigation only, ~2 min) if no session runs; refused while a
   trial runs.
0. **`Remap_TIAGo.cmd`** (only when furniture moved): robot on the X, room still. Starts mapping, opens slow
   keyboard driving; after Ctrl+C asks **y** save / **r** redo (robot back on the X) / **n** discard. Saves as
   `hardware_room_v2_MMDD` (`_2`, `_3` ... if taken) and stops mapping; the next Start uses it.
1. **`Start_TIAGo_Robot.cmd`**: asks the participant code (default `PILOT`) and whether to restart the
   robot session (robot on the X facing C1). It starts the session on the **newest complete map**, shows the
   localization lines and **stops with `NOT READY`** if the robot isn't localized well. Then it opens one
   Windows Terminal window with three panes (or three windows if Windows Terminal is missing):
   - **A Decoder**: already in `eegthingy-new`, started with `--online-headless` (2026-12-14), so the
     first menu is skipped; answer `1` (cap) or `2` (fake EEG), Enter (serial port), `5` (MIRepNet) or
     `1` (EA + FB-CSP), `1`, `1`. Raw EEG, decisions and the console are saved as they happen in
     `eegthingy-new\recordings\diagnostic-sessions\<time>_online_headless_interactive\` (survives
     closing the window or a crash);
   - **B Bridge**: SSH tunnel + EEG bridge for that code; retries until the decoder streams, so the order
     doesn't matter; wait for `connected to eegthingy`;
   - **C Operator**: the keyboard terminal, open directly (`s` / `l` / `r` / `c` / `h`).
2. **`Stop_TIAGo_Robot.cmd`**: stops the bridge and everything of ours, prints the results table
   for the code, and copies the results files (`results_<time>.csv` and `results_<time>_table.tex`,
   the LaTeX table for the paper) into the laptop's `hardware_checks\analysis` folder. To share them,
   commit and push them in GitHub Desktop. The data itself is saved as it happens; Stop only closes
   the recording cleanly (Start does the same for the previous session).

Same thing from any shell on the lab machine (or by SSH):
`~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/easy_session.sh start|status|operator|stop [CODE]`,
`... easy_session.sh drive [slow]`, `... easy_session.sh remap`
(`MAP=hardware_room_v2_MMDD` overrides the newest-map choice).

The launcher window ends with "Press any key to continue": that only closes the launcher; the panes stay.
Not covered by the launchers: power-on (Part 1) and check rounds (Part 5). The parts below are the same steps by hand.

---

## Part 1. Power and network (about 5 min)

1. **Robot:** charger unplugged, power on (robot handbook), wait until it has booted (~2 min). Its Wi-Fi
   hotspot `tiago-128-Hotspot` comes up by itself.
2. **Lab machine:** if it was restarted, **someone must log in at its own screen** once. The container's
   main program is a GUI terminal and won't start without a desktop session (it exits with
   "You need to run terminator in an X environment").
3. **Laptop, window 1:** join the lab machine to the robot's hotspot (harmless if already joined):
   ```powershell
   ssh LAB_USER@LAB_HOST "nmcli connection up tiago-128-Hotspot"
   ```
4. **Only if a later script says "Route to the robot is missing":** at the lab machine (needs the sudo
   password, so type it yourself):
   ```bash
   sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev wlp130s0f0
   ```

The session scripts start the container themselves. To start it by hand (lab machine screen: drop the
`ssh ...` part and the outer quotes; or just `xhost +local:root; docker start tiago-128-dev`):
```powershell
ssh LAB_USER@LAB_HOST 'DISPLAY=:0 XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1) xhost +local:root; docker start tiago-128-dev'
```
Use single quotes in PowerShell: in double quotes PowerShell would replace `$(...)` itself.

---

## Part 2. Drive the robot onto the X (about 5 min)

The keyboard only moves the robot while our bridge (`lab_bridge`) runs, so start a session first.

1. **Window 1, start the bridge + navigation (~2 min):**
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh nav"
   ```
   Wait for `=== Ready ===`. It pauses 30 s on purpose before reconnecting to the robot. A low
   localization score here is expected while the robot isn't on the X yet.
2. **Window 2, open the green shell:**
   ```powershell
   ssh -t LAB_USER@LAB_HOST ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_shell.sh
   ```
3. **Window 2, keyboard driver:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/lab/cmd_vel -p speed:=0.2 -p turn:=0.6
   ```
   Keys: `i` forward, `,` back, `j`/`l` turn on the spot, `k` stop. Keep the window focused; the robot
   stops shortly after you let go.
4. Park on the X facing C1, then `Ctrl+C` in window 2 (leave the green shell open).

---

## Part 3. Refresh the map (about 15 min; first session of the day, or when furniture moved)

Keeps the 8 Nov map frame, so the waypoints, corridor and tape positions stay valid. **The room must be
still:** anyone or anything moving while you map is stored as a wall. Stay out of the laser's view or
stand still.

1. **Window 1, start mapping (~1 min; robot on the X):**
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/refresh_map.sh start"
   ```
   Done when it prints `Mapping continues from hardware_room_v2, robot assumed on START`, then
   `Connection ... closed` (normal: mapping keeps running on the lab machine).
   It always starts from the saved base map, so **to start over** just put the robot back on the X and run
   the same command again; nothing is saved until step 3.
2. **Window 2, slow keyboard driver:**
   ```bash
   ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/lab/cmd_vel -p speed:=0.15 -p turn:=0.4
   ```
   Drive every corridor **both ways**; stop ~3 s and turn slowly at START and at every corner; finish
   around START and park **on the X facing C1** (5-10 min). Then `Ctrl+C`.
3. **Window 1, save (~30 s)**, with today's date as `MMDD`:
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/refresh_map.sh save hardware_room_v2_MMDD"
   ```
   Done when it prints `Saved hardware_room_v2_MMDD`. It also copies the waypoints and corridor mask under
   the new name. A name that already exists is refused.

---

## Part 4. Load the map and check the robot knows where it is (about 3 min)

1. **Window 1** (robot on the X; it doesn't move):
   ```powershell
   ssh -t LAB_USER@LAB_HOST "HW_MAZE_NAME=hardware_room_v2_MMDD ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh experiment"
   ```
   It stops the mapping, starts localization + Nav2 on the new map, seeds the pose at START, then starts
   the coordinator, the laser-alignment guard and a recording.
2. Read these lines:

   | Line | Good |
   |---|---|
   | `READ:` | `localized well -- laser lines up with the map` |
   | `laser vs map, clutter left out:` | 80% or more (2 Dec: 87-91%) |
   | `vs START:` | within ~0.25 m and a few degrees, **and** it matches what you see (2 Dec: -7° = robot pointed slightly right, which it was) |
   | last lines | `ok: coordinator up`, `ok: ... guard running`, `ok: recording session ...`, `=== Ready ===` |

   If `READ` is not "localized well": `hardware_session.sh stop`, put the robot exactly on the X, run it again.

---

## Part 5. Automatic check round (about 10 min; stay by the robot)

The robot drives a scripted trial on its own (with planned wrong turns it backs out of), returns home and
**backs up the last leg from C1 into START**, so it ends facing C1 (deliberate: no 180° turn on the X).

1. **Window 1:**
   ```powershell
   ssh -t LAB_USER@LAB_HOST "AUTO=1 ~/exchange/tiago_ws/hardware_checks/clean_trials.sh 1"
   ```
   Use `5` instead of `1` for the full 5-in-a-row check required before participants.
2. Read the table and the last lines:

   | Column | Good |
   |---|---|
   | `return` | `HOME_REACHED` |
   | `guard` / `paused` / `held` / `reloc` | 0 (non-zero is allowed if the verdict says `recovered`) |
   | `recov` (Nav2 recovery) | 0 |
   | `at_start` | `ok_80%` or more |
   | `closest to tape` | robot centre ≥ 0.35 m (`no drift`) |
   | `verdict` / last line | `clean` / `PASS` |

   2 Dec (map `hardware_room_v2_1202`): clean, min alignment 45%, START 90%, closest 0.52 m (edge 0.24 m).

---

## Part 6. Restart the session for the participant (about 3 min)

Tags the trial log and recording with the participant code (`PILOT`, `S01`, ...). Robot on the X:
```powershell
ssh -t LAB_USER@LAB_HOST "HW_MAZE_NAME=hardware_room_v2_MMDD PARTICIPANT=PILOT ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh experiment"
```
Check the same lines as Part 4. **This closes any operator terminal that was open** (window C); start it again.

---

## Part 7. EEG link test with fake EEG (about 10 min, no cap needed)

Proves laptop → lab machine → robot before anyone is capped. Device `2` ignores the cap.

1. **Window A, decoder:**
   ```powershell
   cd $HOME\Documents\GitHub\eegthingy-new; uv run python classifier/run.py --online-headless
   ```
   `--online-headless` skips the first menu and turns on the crash-safe recorder (raw EEG, decisions,
   console in `recordings\diagnostic-sessions\`; 2026-12-14). Answer: `2` (Synthetic) → the **"Foundation: MIRepNet"** line (`5`; check the
   number, the menu can change) → `1` (with calibration) → `1` (saved model). Let both 30 s calibration
   phases run.
2. **Window B, tunnel + bridge** (subject `TEST` keeps this out of the participant data):
   ```powershell
   ssh -t -R 8765:127.0.0.1:8765 LAB_USER@LAB_HOST ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/run_bci_bridge.sh TEST --max-wrong 3
   ```
   `-R 8765:...` makes the laptop's decoder appear on the lab machine's port 8765; the bridge forwards
   decoder votes to the robot's decision topic. Good: `connected to eegthingy at ws://127.0.0.1:8765`.
3. **Window C, operator terminal:** open the green shell (Part 2 step 2), then:
   ```bash
   ros2 run tiago_bci_experiment bci_decision_publisher --ros-args -p mode:=interactive
   ```
4. **Window C:** `s` + Enter. The robot drives to C1; window B prints `C1: window open, target RIGHT`.
   - With fake EEG the decoder's confidence stays ~0.5-0.7, below its 0.85 floor, so it **abstains and
     the bridge sends nothing**. That is correct (2 Dec). Answer with `l`/`r` in window C instead; the
     robot acting on it proves the decision topic reaches the robot.
   - A line `C1 attempt 1: LEFT conf ... -> correct|wrong` means a decoder vote was sent.
5. **Stop the trial:** `c` + Enter, **then** `h` + Enter (HOME is ignored while a trial is still running).
   Wait until the robot has backed onto the X. `Ctrl+C` in windows A and B.

---

## Part 8. Live EEG session (cap on)

1. **Cap (~15-20 min):** gel the 15 decoder electrodes **Cz, Pz, C3, C4, T5, T6, Fz, F7, F8, F3, F4, T3,
   T4, P3, P4** plus reference and ground (C3, Cz, C4 matter most). OpenBCI dongle in the laptop, board on.
   **Signal check (~2 min):** open the OpenBCI GUI, start the board: railed % near 0 on every channel,
   tens of µV, blinks visible on Fz/F3/F4. If all channels rail at 100 % (14 Dec), check reference and
   ground first, then power-cycle board and dongle, gain x24 / Normal / Bias / SRB2, batteries, gel.
   **Close the OpenBCI GUI** before window A (only one program can use the board).
2. **Window A, decoder with the real board:** same command as Part 7, but device **`1` (USB)**:
   `1` → Enter (serial port) → MIRepNet (`5`) → `1` → `1`. A port/board error here means the cap isn't
   being read. **Before the first trial, do the 60 s imagery check** (rest 20 s, RIGHT 20 s, LEFT 20 s):
   window A must switch between `1` (LEFT) and `2` (RIGHT) with the imagery. If it stays on one class
   (14 Dec: stuck on RIGHT at 100% for 4 min), don't start trials; recalibrate first.
   Calibration: 30 s imagining left and right hand movements, alternating; then 30 s relaxed.
3. **Window B:** the Part 7 command with the participant code instead of `TEST`:
   ```powershell
   ssh -t -R 8765:127.0.0.1:8765 LAB_USER@LAB_HOST ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/run_bci_bridge.sh PILOT --max-wrong 3
   ```
4. **Window C:** operator terminal (Part 7 step 3). Per trial: `s` starts; the robot stops at each corner
   and the bridge sends the participant's decision. After 3 wrong decisions at one corner the bridge prints
   `operator decides`; answer with `l`/`r`. At the end of a trial: `h` returns home.
   To stop a trial early: `c`, then `h`.
5. Between trials: robot back on the X facing C1 (it backs in by itself). Rules: checklist "Between trials".
   Each decision is logged to `bci_data/<code>/eegthingy_<time>_events.csv`.

---

## Part 9. End of session (about 1 min)

1. `Ctrl+C` in windows A, B, C.
2. **Window 1, stop everything of ours** (closes the recording cleanly; the robot needs nothing restored):
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh stop"
   ```
   (Or double-click `Stop_TIAGo_Robot.cmd`: steps 2 and 3 in one, and it copies the results files to
   the laptop.)
3. Results table for the paper (written to `hardware_checks/analysis/results_<time>.csv` and
   `results_<time>_table.tex` on the lab machine):
   ```powershell
   ssh -t LAB_USER@LAB_HOST "cd ~/exchange/tiago_ws && python3 hardware_checks/analysis/session_results.py --participant PILOT"
   ```
4. Robot: power down per the handbook (Home motion, hold the wrist, On/Off for 1 s), charger back on.

---

## When something goes wrong

| Symptom | Cause | Fix |
|---|---|---|
| `container ... is not running`, or "You need to run terminator in an X environment" | lab machine restarted, nobody logged in at its screen | log in at the lab machine's screen, re-run the command |
| `Route to the robot is missing` | route lost after reboot | Part 1 step 4 (sudo, at the lab machine) |
| `robot 10.68.0.1 not answering` | robot off or hotspot not joined | Part 1 steps 1 and 3 |
| `h` does nothing mid-trial | HOME only works when no trial is running | `c` first, then `h` |
| Operator terminal stops responding after a session restart | `hardware_session.sh` closes it | start it again in the green shell |
| Bridge connected but no `attempt` lines | decoder confidence below its 0.85 floor (abstaining) | normal on fake EEG; with the cap, check electrode contact/calibration; operator answers with `l`/`r` |
| `eegthingy not reachable ... retrying` | decoder not running or tunnel closed | start window A first, then window B |
| Robot heads for the tape | localization error | e-stop / physically stop it, `c` in window C; see checklist |
| `READ:` not "localized well" | robot not on the X, or room changed | park exactly on the X and re-run; refresh the map if furniture moved |
| Refresh shows people as walls | movement during mapping | redo Part 3 with the room still |
| Session suddenly gone (`easy_session.sh status`: no session), robot idle | the container's terminal window on the lab machine's screen was closed (2 Dec, 23:19): that stops the container and everything in it | don't close that window; start the session again |
| Bridge pane: `remote port forwarding failed for listen port 8765` | an older tunnel still holds port 8765 | close the old bridge window (or wait ~1 min) and start the bridge again |
