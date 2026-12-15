# TIAGo maze: hardware session checklist (DRAFT for supervisor review)

Draft 9 Nov 2026, **updated 20 Nov** after the 19 Nov pilot (first tape crossing, caused by
a localization error in a busy room), and **again late 20 Nov** after the evening pilot (the
position estimate slides along the corridor on the last return leg; fixed by re-localizing at
START after each return), and **21 Nov**: the last return leg now backs up into START. Items marked **[decide]** need the supervisor's
decision before participant sessions.

## Roles (minimum two people)

| Role | Where | Job |
|---|---|---|
| **Safety observer** | Standing beside the maze, e-stop within reach (wireless or on the robot) | Watches the robot, not the screen. Presses the e-stop on any criterion below. |
| **Operator** | At the lab workstation | Runs the session script, the decoder laptop and the keyboard terminal; answers decisions when the program hands over; types `c` (CANCEL) when asked. |

**[decide]** Is a third person required during participant (EEG) sessions, so the operator isn't also looking after the participant?

## The room (new, 20 Nov)

The robot finds its position by matching its laser to a map. The area outside the rope
changes from day to day, and **people moving near the maze confuse it**.

1. **Everyone stays still and outside the rope while the robot moves**: seated or standing in
   one place, not walking around the maze. The participant and the observer keep their positions.
2. Nobody stands or sits **past the START end** of the corridor (the desk area).
3. If furniture near the maze moved since the last session, refresh the map first (below).
4. The **last return leg (C1 -> START) is driven in reverse** (since 21 Nov): at C1 the robot turns
   to face C1's direction and backs about 5.5 m into START at 0.12 m/s. Nothing it can't see
   is behind it: **keep the corridor between C1 and START clear, and the safety observer watches the
   space behind the robot on that leg.** It can stop up to ~0.3 m off the X; the between-trials step
   below checks it.

## Before the session (about 35 min on a refresh day, 10 min otherwise)

1. Maze area clear: no bags, cables or people inside the rope boundary.
2. Robot powered on, **charger unplugged**, arm in its home position, robot parked **on START** facing C1.
3. Lab workstation on the robot's hotspot (`nmcli connection up tiago-128-Hotspot`).
   **No Bluetooth audio on the workstation** (speakers, headphones): its Wi-Fi and Bluetooth share
   one chip (Intel BE200) and the hotspot is 2.4 GHz. On 20 Nov a connected speaker cost more than
   half the laser scans and added up to 3 s of delay.
4. **Map refresh (first session of the day, or after the room changed; ~20 min):** with **the
   room completely still**, run `container_setup/hardware/refresh_map.sh start`, drive every
   corridor both ways by keyboard (slow, a full turn at START and at each corner), then
   `refresh_map.sh save hardware_room_v2_MMDD`. Use that name below as `HW_MAZE_NAME`.
   **End the drive with the robot back on the X, facing C1** (on 20 Nov it was left near C1).
5. Start our side, with the participant code:
   `HW_MAZE_NAME=hardware_room_v2_MMDD PARTICIPANT=S01 hardware_session.sh experiment`.
   The robot must sit **exactly on the X, facing C1**: the start-up seed assumes it (on 20 Nov a
   robot 0.6 m ahead and 0.15 m left failed the check). If it's elsewhere, give its spot
   (`SEED_POINT=...`); if unsure, run `hardware_checks/where_am_i.py`.
6. Required output: `READ: localized well`, `keepout mask received`, `laser-alignment guard running`,
   `recording session to ...`. Anything else means no autonomous motion.
7. **Clean-trials check (first session of the day): `hardware_checks/clean_trials.sh 5` must print
   `PASS`** (5 trials with returns in a row, no guard stop, no recovery move, no drift seen, and a
   confident pose at START after each return: it checks START read-only, column `at_start`, and asks you to drive onto the X and press Enter when it reads 60-79%).
   `AUTO=1 hardware_checks/clean_trials.sh 5` runs it without prompts (drift judged from the logged
   closest approach to the tape: robot centre >= 0.35 m; the safety observer still watches).
   No participant session on a day this hasn't passed.
8. RViz closed (it starves the planner).
9. Safety observer tests the e-stop once with the robot stationary, then releases it.

## Decoder laptop (EEG sessions)

Full command sequence: [`operator_quickstart.md`](operator_quickstart.md) Parts 7-8 (link test with fake EEG first).

1. Laptop on the same network as the workstation; SSH key login works (`ssh -o BatchMode=yes LAB_USER@LAB_HOST echo ok`).
2. Signal check in the OpenBCI GUI (railed % near 0, blinks on Fz/F3/F4), close the GUI, then start the decoder
   (MIRepNet in `eegthingy-new`, `classifier/run.py --online-headless` or BCI Studio) **with live calibration**.
   Do the 60 s imagery check (rest / RIGHT / LEFT, 20 s each) before the first trial; don't start if the output is stuck on one class.
3. Connect: BCI Studio's TIAGo session (ROS setup = `container_setup/hardware/bci_lab_env.sh`, domain 77), or by hand:
   `ssh -t -R 8765:127.0.0.1:8765 LAB_USER@LAB_HOST ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/run_bci_bridge.sh S01`.
4. Keep the keyboard decision terminal open: **after 3 wrong decisions at one corner the program
   stops sending and the operator answers with `l`/`r`** (also when the decoder stays stuck after a mistake).

## Press the e-stop immediately if

1. The robot's footprint is about to touch or cross the tape.
2. Anyone (or anything) enters the corridor ahead of the robot.
3. The robot moves when no trial or return is running.
4. The robot drives clearly away from the corridor's direction (e.g. angling toward the tape at the start of a leg), or spins more than one full turn.
5. The robot is moving faster than walking pace (cap is 0.25 m/s; anything visibly faster is a fault).
6. Anything unexpected that the observer can't explain within a second. When in doubt, press it.

Pressing the e-stop is never wrong. After a press: the operator types `c` (CANCEL), notes the time and reason (see Logging), and nobody restarts until both people agree why it happened.

## What the software does by itself (so nobody is surprised)

| Message | Meaning | Operator action |
|---|---|---|
| `LOCALIZATION GUARD ... sending CANCEL` | laser stopped matching the map while driving; trial cancelled, robot stopped | Note it; re-check localization at START before continuing |
| `no laser scan for ... sending PAUSE` then `PAUSED ...` | robot data stopped arriving (Wi-Fi gap); the leg is stopped and resumes by itself once data and alignment are back (up to 15 s) | Nothing if it resumes. If it ends in `not trusted ... robot kept still`, treat as a cancelled trial |
| `AUTO-RELOCALIZE ...: searching for the true pose` then `result ... re-seeded` | the robot lost its pose, stopped, and found it again from the laser (21 Nov) | Nothing; watch that the next leg is on track. `nothing sent` / `ambiguous` = it will time out: put it on the X and re-seed |
| `LOCALIZATION GUARD: ... robot still -- no command` | alignment is poor but the robot is not moving | Nothing; the coordinator holds and searches |
| `NO LASER` repeating while the robot stands still | the laser stream stopped for good (20 Nov: after a Wi-Fi stall) | No more trials. Restart the robot, then our side (`hardware_session.sh stop`, then `experiment`) |
| `Holding goal ...: localization not trusted` | robot won't start a leg until localization looks good; waits up to 10 s | Nothing; if it ends in `not trusted ... robot kept still`, treat as a cancelled trial |
| `operator decides (keyboard l/r)` | 3 wrong decisions at this corner, or the decoder is stuck | Answer with `l`/`r` (the correct turn) |
| turns on the spot at each corner on the way home | intended (slow 0.3 rad/s turn before each return leg) | Nothing |
| at C1 on the way home it turns away from START, then reverses slowly into START | intended (back-up last leg, 21 Nov) | Watch behind the robot; e-stop if anything is in the corridor |
| `Back-up into START: ... beside the START line` / `time limit` | the reverse leg stopped early (drifted 0.25 m sideways, or too slow) | Treat as a cancelled trial; drive it onto the X, re-seed |

## Operator cancels the trial (`c` + Enter) if

1. The robot stops moving for more than 30 s outside a decision window.
2. The Wi-Fi link drops (the base stops by itself after 0.5 s; the trial can't be resumed).
3. The participant asks to stop, or shows discomfort. **[decide]** wording for participant sessions.

## Abort the whole session if

1. Two cancelled trials in a row for the same reason (including guard stops or "not trusted" holds).
2. Localization check at START doesn't read `localized well` after re-seeding.
3. **Any boundary contact (footprint on the tape), even if the trial completed.** Then: no participant
   trials until the cause is understood and `clean_trials.sh 5` passes again.
4. Any e-stop for an unexplained reason.

**[decide]** After a boundary contact, what's required before the next session (proposal: map refresh + 5 clean trials).

## Between trials

1. After TRIAL_COMPLETE, type `h` (HOME). Wait until the decision terminal shows the coordinator back in `IDLE` (about 3 min).
2. **Check localization at START** (about 5 s, read-only; laser odometry keeps the estimate accurate,
   and automatic re-seeding did harm on 20 Nov). In a lab shell:
   ```bash
   python3 /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/relocalize_here.py
   ```
   - `current pose` **80% or more**: go on (a few cm off the X is fine).
   - **60-79%**: reset: drive the robot onto the X by keyboard (facing C1), then re-seed (below).
     On 20 Nov a trial started from ~65% lost its position on the first leg.
   - below 60%: localization was lost on the way home: note it as a failed return, then reset:
     `HW_MAZE_NAME=hardware_room_v2_MMDD bash .../container_setup/hardware/seed_start_pose.sh`
     (must print `READ: localized well`). Never re-seed while a trial or return is running.
3. The observer confirms the robot is **on the X**, facing C1.
4. Don't start the next trial while anyone is inside the boundary or walking near the maze.

## Logging

- Automatic: one CSV row per decision (`trial_log_HW_*.csv`, now including who decided: decoder or keyboard), the session recording (`hardware_checks/bags/session_*`), guard and coordinator logs, and the decoder's events CSV.
- **E-stop presses are NOT recorded automatically.** The operator writes each press in the session notes: time, trial number, corner, reason, who pressed it. **[decide]** a paper or spreadsheet format.
- Results table afterwards: `python3 hardware_checks/analysis/session_results.py --participant S01`.

## End of session

1. Robot stationary, nobody in the maze.
2. Run `hardware_session.sh stop` (about 40 s; closes the recording, waits before releasing the robot link).
3. Nothing on the robot needs restoring; it was never modified. Power down with the handbook procedure if done for the day.
