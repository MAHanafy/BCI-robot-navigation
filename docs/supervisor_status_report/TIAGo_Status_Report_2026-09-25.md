# TIAGo Virtual-Corridor Maze: Where the Project Stands

**Project status report: simulation complete, hardware next**

Can a Nav2 keepout mask (floor tape in the real room, with no physical walls) safely keep a keyboard- or BCI-driven TIAGo-128c inside a six-corner decision maze?

| | |
|---|---|
| **Prepared by** | Hunter Grieser |
| **As of** | 25 Sep 2026 |
| **Stack** | ROS 2 Humble · Nav2 · PAL alum 25.01 |

---

## Bottom line

**The full experiment pipeline works reliably in simulation.** The maze matches the real room's dimensions. The robot navigated it cleanly in **15 of 15** independent trials. It recovered from a wrong turn at **every one** of the six corners, and it ran back-to-back trials with an automatic return to START. Every sim test uses the gate criteria from the original test plan.

**Hardware preparation is done, and it requires no changes to the robot.** Navigation will run on the lab workstation. The robot keeps its shipped software; its own navigation is only paused for each session. This setup has been rehearsed end to end in simulation. The next step is the first session with the physical robot: a connection check, then mapping the room.

---

## Headline results (six-corner maze, simulation)

| Result | What it means |
|---|---|
| **15/15** | Independent full trials, all six corners correct, zero recoveries (107–135 s each) |
| **6/6** | Corners where a wrong turn drove into the dead end and was then corrected |
| **3/3** | Back-to-back trials in one session, with automatic return to START between them |
| **0.35 m** | Closest approach to the corridor boundary across the 15-trial sweep (range 0.35–0.80 m) |

Trials were driven by a scripted mock BCI (0.88–0.92 confidence) and also run by hand with the keyboard interface. A screen recording of a keyboard trial exists.

---

## Progress against the test plan: go/no-go gates G0–G8

The gates come from the original test plan. Sim results are logged in `protocols/phase_test_protocols.md`. The hardware column shows what still has to be repeated on the physical robot.

| Gate | Requirement | Simulation | Physical robot |
|---|---|---|---|
| **G0** | Communications: stable ROS 2 discovery, RViz display | ✅ Pass | 🟡 Tooling ready. Earlier connection check recorded in the plan; repeat it with the new preflight script. |
| **G1** | Localization: correct pose, laser aligned, no jumps | ✅ Pass | ⬜ Needs room map |
| **G2** | Ordinary Nav2: short goals and an obstacle test | ✅ Pass. 0.5 m and 1.3 m goals; the robot detoured about 0.9 m around a placed box. | ⬜ Pending |
| **G3** | Manual route: 3 repetitions of a waypoint route | ✅ Pass. 15/15 goals after an AMCL fix (see below). | ⬜ Pending |
| **G4** | Static keepout: mask aligned, both costmaps verified, no motion | ✅ Pass. A goal placed inside the keepout was rejected, and the robot never moved. | ⬜ Needs hardware mask |
| **G5** | Physical keepout: 10 supervised trials, zero boundary entry | ✅ Sim analogue passes. 0/10 footprint violations on the T-maze, and 15/15 clean on the six-corner maze. | ⬜ Core hardware test |
| **G6** | Keyboard coordinator: pause, select, navigate, cancel, log | ✅ Pass, including hand-run keyboard trials | ⬜ Pending |
| **G7** | EEG dry run: offline decisions, including no-decision | ✅ Mock BCI passes. Valid decisions accepted, low confidence rejected, timeout gives NO_DECISION with no motion. | ⬜ Classifier bridge not built |
| **G8** | Physical EEG: authorized, supervised full trial | n/a | ⬜ Needs IRB + G0–G7 |

---

## The test environment: the maze the planner sees

![Keepout mask of the six-corner maze: a white serpentine corridor through dark lethal regions, with START, corners C1 to C6 and GOAL marked along the true path, and short red dead-end stubs at each corner.](six_corner_keepout_figure.png)

*The keepout mask as loaded into both costmaps. Dark = lethal, white = drivable, amber = cost ramp. The red stubs are the wrong-turn dead ends.*

| | |
|---|---|
| **Room** | 250 × 350 in (6.35 × 8.89 m), a dedicated taped area inside a larger open room |
| **Corridor** | 60 in (1.524 m) clear width; robot footprint 0.55 m diameter |
| **Route** | START → C1…C6 → GOAL. Correct turns: L, L, R, R, L, L |
| **Decisions** | Every corner is a real fork. A wrong answer drives into a dead end and reopens the same decision. |
| **Mask** | 126 × 178 cells at 0.05 m, with a baked cost ramp near the edges |

The corridor's walls exist only in software. That is the premise of the study: the tape is a visual cue for the subject, and the keepout mask is what actually constrains the robot.

> The mask is a navigation constraint, not a certified safety barrier. On hardware it sits on top of the laser obstacle layers, a supervisor, cancellation and the e-stop, as the plan requires.

---

## What was built: system components

- **Experiment coordinator** (ROS 2 node): the trial state machine. It handles six sequential decisions, wrong-turn dead ends and corrections, decision windows, cancel/HOME, a stall timeout, and per-decision CSV logging (timing, latency, confidence, boundary clearance, localization warnings).
- **Decision input**: an interactive keyboard terminal that shows live "decision window open / closed" status. There is also a scripted mock BCI for automated sweeps, with valid, low-confidence and timeout cases.
- **Maze generators**: these produce the map, the keepout mask, the waypoints (including dead-end nodes) and a matching Gazebo world from the room drawing.
- **Navigation configuration**: PAL's navigation settings with documented fixes. These cover AMCL recovery, laser self-occlusion filtering, goal tolerances, the progress checker, and the keepout filter on both costmaps.
- **Diagnostics**: a laser-visibility check for open rooms, a keepout-bypass test, a coverage sweep, and a presentation-quality renderer for the mask figure.
- **Run scripts**: one command each for an automated demo, a multi-trial sweep, and a keyboard session.

---

## Problems found and fixed along the way

Several results only became trustworthy after a failure was traced to its real cause. Each fix below was verified with a rerun, not just a code change.

| Problem | When | Cause | Fix and evidence |
|---|---|---|---|
| **AMCL recovery disabled** | G3 · 1 Sep | PAL's shipped config set AMCL's recovery rates to 0. Once localization drifted, it could never recover. | Restored the standard Nav2 values. The route test went to 15/15 goals. |
| **No margin at keepout edges** | Phase 7 · 1 Sep | Nav2 does not inflate keepout cells. The corridor edge went from free straight to lethal, and the robot clipped it on turns (up to 5/10 footprint violations). | Widened the corridor and baked a cost ramp into the mask. Result: 0/10 violations, 0.45 m minimum clearance. |
| **Simulator loaded an empty world** | Six-corner · 15 Sep | A one-word filename mismatch made Gazebo silently load no walls at all. 626 of 666 laser beams saw nothing, and localization collapsed. | Corrected the filename, discarded every result from that period, and re-ran from scratch. The re-run gave 15/15 clean trials. A laser-visibility check now guards against this. |
| **Correction at the last corner failed** | Wrong turns · 21 Sep | After a wrong turn at C6, the robot had to turn 180° from an off-center pose, and the corridor had no room for it. The failure was reproducible (21 recoveries, then abort). | Added a re-centering step before the final leg. That trial now completes cleanly with 0.55 m clearance. |
| **Return-to-START stalled silently** | Reset · 21 Sep | A single long navigation goal back through the maze could freeze with no error logged. | HOME now returns corner by corner, pausing to settle at each (about 3.8 min). A 300 s stall timeout backs it up. Result: a 3/3 back-to-back session. |
| **Launch could skip the keepout** | HW rehearsal · 23 Sep | With default settings, the mask server failed to load, and Nav2 drove on with no corridor at all and no error. Recorded results were unaffected, because every script passed explicit file paths. | The launch now refuses to start if a file is missing, and the coordinator refuses START until the mask has actually been received and matches. Both refusals were tested. |

---

## Next phase: moving to the physical robot, with no changes to it

**Constraint:** no files or code on the TIAGo are modified. The plan's safety control #10 (no changes to the production navigation config without backup and rollback) is met by never changing it at all.

```text
ROBOT (as shipped)                       LAB WORKSTATION (Docker, same PAL software)
drivers, laser  ── scan ───────────────▶ localization (AMCL) + saved room map
base controller ── odometry ───────────▶ Nav2 planner/controller + keepout mask
robot model     ── transforms ─────────▶ experiment coordinator + keyboard / BCI
twist_mux      ◀── velocity (priority 10) ─ Nav2 output
  joystick (priority 100) always overrides · base stops if Wi-Fi stalls > 0.5 s
```

- The robot's own navigation is paused per session with PAL's `pal module stop`. PAL's source confirms this writes nothing on the robot, and a reboot restores it. The persistent `disable` command is explicitly avoided.
- The workstation connects with PAL's own connection method (`pal_connection_cli`), over the robot's Wi-Fi hotspot. Ethernet stays on the internet.
- The navigation stack is the exact configuration validated in simulation, launched without the simulator.

### Remaining steps, in order

| # | Step | Status | Details |
|---|---|---|---|
| 1 | Workstation tooling | ✅ Done | Connection shell, read-only preflight check, hardware navigation launch, runbook. Rehearsed in sim: full trial, 128 s. |
| 2 | Connect and run the read-only preflight | ▶️ Next | Confirms the domain ID, topics, laser specs, twist_mux settings and clock offset. Then pause the robot's own navigation. |
| 3 | Map the room once (SLAM) | ⬜ Pending | Joystick-driven from the START mark, so the map origin is START. Redo only if the room changes. |
| 4 | Measure the tape; generate the hardware mask and waypoints | ⬜ Pending | Same generator as sim, aligned to the real map. Check laser visibility at START, mid-legs and GOAL. |
| 5 | G1–G4 on hardware | ⬜ Pending | Localization, short goals, route, then static keepout checks with no motion. |
| 6 | G5: ten supervised keepout trials | ⬜ Pending | Low speed, two people, e-stop observer, zero boundary entries required. |
| 7 | G6 keyboard trials on hardware, then G7 EEG dry run | ⬜ Pending | Requires building the live classifier bridge. |
| 8 | G8 physical EEG trial | ⛔ Blocked | Only after IRB/institutional approval and all earlier gates. |

---

## Open risks and known gaps

- **Simulation is not the room.** In sim, walls were always within laser range. The real maze is open floor inside a larger room, so localization may have less to lock onto. The laser-visibility check is designed to measure exactly this.
- **Wi-Fi is now in the control loop.** Velocity commands travel over the hotspot. twist_mux's 0.5 s timeout fails safe (the robot stops), but dropouts could interrupt trials. Robot/workstation clock offset is also measured by the preflight.
- **E-stop criteria are not yet written down.** They should be defined before G5: when the observer intervenes, and how that is logged.
- **One intermittent Nav2 failure is unexplained** (a silent 27–56 s failure seen only during earlier reset legs). It has not recurred since the fixes, but it was never root-caused.
- **Not yet built:** the live EEG classifier bridge, and an analysis script over the trial CSVs (the log schema already supports it).

---

## Where everything lives

| What | Path |
|---|---|
| Test log (every result above) | `tiago_ws/src/protocols/phase_test_protocols.md` |
| Original plan and gates | `Tiago Reference Material/TIAGo_Nav2_BCI_Keepout_Test_Plan.md` |
| Hardware runbook | `tiago_bci_experiment/container_setup/hardware/README.md` |
| Coordinator | `tiago_bci_experiment/experiment_coordinator.py` |
| Trial CSV logs | `install/tiago_bci_experiment/share/tiago_bci_experiment/logs/` |

---

*All results are from Gazebo simulation of the TIAGo-128c using the same PAL software as the robot. No physical-robot navigation trials have been run yet.*
