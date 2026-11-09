# TIAGo maze: hardware session checklist (DRAFT for supervisor review)

Draft 9 Nov 2026, based on the G1–G6 sessions (7–9 Nov). Items marked
**[decide]** need the supervisor's decision before participant sessions.

## Roles (minimum two people)

| Role | Where | Job |
|---|---|---|
| **Safety observer** | Standing beside the maze, e-stop within reach (wireless or on the robot) | Watches the robot, not the screen. Presses the e-stop on any criterion below. |
| **Operator** | At the lab workstation | Runs the session script, answers decisions (keyboard) or monitors the BCI, types `c` (CANCEL) when asked. |

**[decide]** Is a third person required during participant (EEG) sessions, so the operator isn't also looking after the participant?

## Before the session (about 10 min)

1. Maze area clear: no bags, cables or people inside the rope boundary. Nobody walks through during trials.
2. Robot powered on, **charger unplugged**, arm in its home position.
3. Lab workstation on the robot's hotspot (`nmcli connection up tiago-128-Hotspot`).
4. Run `hardware_session.sh experiment`. If the robot isn't on START, give its spot: `SEED_POINT=GOAL ... experiment`. If unsure where it is, run `hardware_checks/where_am_i.py` first.
5. Required output: `READ: localized well`, `keepout mask received`, `laser-alignment guard running`. Any other result means no autonomous motion.
6. RViz closed (it starves the planner).
7. Safety observer tests the e-stop once with the robot stationary, then releases it.

## Press the e-stop immediately if

1. The robot's footprint is about to touch or cross the tape.
2. Anyone (or anything) enters the corridor ahead of the robot.
3. The robot moves when no trial or return is running.
4. The robot drives clearly away from the corridor's direction, or spins more than one full turn.
5. The robot is moving faster than walking pace (cap is 0.25 m/s; anything visibly faster is a fault).
6. Anything unexpected that the observer can't explain within a second. When in doubt, press it.

Pressing the e-stop is never wrong. After a press: the operator types `c` (CANCEL), notes the time and reason (see Logging), and nobody restarts until both people agree why it happened.

## Operator cancels the trial (`c` + Enter) if

1. The robot stops moving for more than 30 s outside a decision window.
2. The workstation shows `LOCALIZATION GUARD` or `HARDWARE LOCALIZATION STOP` (these cancel automatically; confirm the robot stopped).
3. The Wi-Fi link drops (the base stops by itself after 0.5 s; the trial can't be resumed).
4. The participant asks to stop, or shows discomfort. **[decide]** wording for participant sessions.

## Abort the whole session if

1. Two cancelled trials in a row for the same reason.
2. Localization check at START doesn't read `localized well` after re-seeding.
3. Any boundary contact (footprint on the tape), even if the trial completed.
4. Any e-stop for an unexplained reason.

**[decide]** After a boundary contact, what's required before the next session (re-run of G5? number of trials?).

## Between trials

1. After TRIAL_COMPLETE, type `h` (HOME). Wait until the decision terminal shows the coordinator back in `IDLE` (about 2 min 10 s).
2. Don't start the next trial while anyone is inside the boundary.

## Logging

- The coordinator writes one CSV row per decision automatically (`trial_log_HW_*.csv`): timing, decision, confidence, clearance, localization warning, cancel reason.
- **E-stop presses are NOT recorded automatically** (the e-stop acts on the robot directly). The operator writes each press in the session notes: time, trial number, corner, reason, who pressed it. **[decide]** a paper or spreadsheet format.

## End of session

1. Robot stationary, nobody in the maze.
2. Run `hardware_session.sh stop` (takes about 40 s; it waits before releasing the robot link).
3. Nothing on the robot needs restoring; it was never modified. Power down with the handbook procedure if done for the day.
