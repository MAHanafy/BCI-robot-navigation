# TIAGo Virtual-Corridor Maze: Where the Project Stands

**Project status report: the physical robot runs the full maze; the EEG bridge is next**

Can a Nav2 keepout mask (floor tape in the real room, with no physical walls) safely keep a keyboard- or BCI-driven TIAGo-128c inside a six-corner decision maze?

| | |
|---|---|
| **Prepared by** | Hunter Grieser |
| **As of** | 9 Nov 2026 (previous report: 25 Sep 2026, simulation only) |
| **Stack** | ROS 2 Humble · Nav2 · PAL alum 25.01 |

---

## Bottom line

**The physical robot now runs the full six-corner maze through the experiment coordinator, held inside the taped corridor by the keepout mask alone.** It passed gate G5, ten supervised keepout trials (10 of 10 completed, every dead end used at least once, closest approach to the boundary 0.41 m, no e-stop). It also passed gate G6, keyboard trials with a human operator (3 of 3). Between trials it drives itself back to START.

**Nothing on the robot was changed, not even temporarily.** All mapping, localization, navigation and the experiment itself run on the lab workstation. A single bridge process is the only thing on the robot's network, and the only thing it sends back is the velocity command.

**Next:** the EEG classifier bridge (gate G7), with written e-stop criteria, before any participant session (G8, which needs IRB approval).

---

## Headline results (physical robot, 7–9 Nov 2026)

| Result | What it means |
|---|---|
| **10/10** | G5: supervised full trials through the coordinator, scripted decisions, wrong turns at all six corners across the set |
| **3/3** | G6: full trials driven from the keyboard decision terminal (two by a human operator) |
| **0.41 m** | Closest approach to the corridor boundary in any G5/G6 trial (range 0.41–0.72 m per leg) |
| **0** | Nav2 recovery behaviours in the final configuration (G5 trials 3–10 and all G6 trials), and 0 e-stops |
| **127–143 s** | Autonomous return to START between trials, arriving 0.15–0.25 m from the tape |
| **134–178 s** | Full trial with all decisions correct, at the 0.25 m/s speed cap (about 220–275 s with several wrong turns) |

---

## Progress against the test plan: go/no-go gates G0–G8

Details for every row are in `protocols/phase_test_protocols.md`.

| Gate | Requirement | Simulation | Physical robot |
|---|---|---|---|
| **G0** | Communications | ✅ Pass | ✅ Pass. Three lab-side network blockers fixed (domain ID, route, firewall); a two-network bridge cut Wi-Fi round trip from ~170 ms back to ~8 ms. |
| **G1** | Localization at rest and while driving | ✅ Pass | ✅ Pass, after the fixes below. Final localizer: 77% of laser hits within 10 cm of the map while moving (median), 81–94% when stopped. |
| **G2** | Ordinary Nav2 goals | ✅ Pass | ✅ Pass. All 7 maze legs forward and all 7 back, one goal at a time. |
| **G3** | Repeated route | ✅ Pass | ✅ Covered by G2 (full route forward and back) plus 13 full coordinator trials in G5 and G6. |
| **G4** | Static keepout check | ✅ Pass | 🟡 Mostly. Mask confirmed in both costmaps; Nav2's planner planned 26/26 legs (every forward, wrong-turn, correction and return leg) all ≥ 0.56 m from the boundary. The "goal placed inside the keepout is refused" test has not been repeated on hardware. |
| **G5** | 10 supervised keepout trials, zero boundary entry | ✅ Pass | ✅ **Pass, 10/10** (8 Nov). |
| **G6** | Keyboard coordinator trials | ✅ Pass | ✅ **Pass, 3/3** (9 Nov). Wrong-turn retry improved (see below). |
| **G7** | EEG dry run | ✅ Mock BCI passes | ⬜ Next. The classifier bridge is not built yet. |
| **G8** | Physical EEG trial | n/a | ⛔ Needs IRB approval plus G0–G7. |

---

## The real maze

| | |
|---|---|
| **Area** | Taped corridor inside a larger open room, mapped with the robot's own laser (map `hardware_room_v2`) |
| **Corridor** | 60 in (1.524 m) clear width; robot footprint 0.55 m |
| **Route** | START → C1…C6 → GOAL, legs 2.0–5.5 m. Correct turns as taped: **R, R, L, L, R, R**. The tape turned out to be the mirror image of the reference drawing, so the generated maze follows the tape, not the drawing. |
| **Decisions** | Every corner is a real fork with a dead-end stub (0.10–1.50 m, limited by the room's rope boundary) |
| **Positions** | START, every corner and GOAL were recorded by parking the robot on the tape, then the mask and waypoints were generated from those points |

The keepout mask is the robot's only "wall". It's a navigation constraint, not a certified safety barrier; on hardware it sits on top of the laser obstacle layers, a two-person protocol, an independent software stop and the e-stop.

---

## How it runs without touching the robot

```text
 ROBOT (as booted, untouched)                LAB WORKSTATION (Docker, same PAL software)
 laser, odometry, transforms ─┐
 robot clock (~50 h behind) ──┼─ lab_bridge ─▶ private network: our map, localization,
 its own localization ────────┘  (dropped)     Nav2 + keepout mask, experiment coordinator,
 twist_mux ◀── /cmd_vel ◀──── lab_bridge ◀──── keyboard / BCI input, safety guard
   joystick always overrides · base stops if commands stop for 0.5 s · bridge clamps speed
```

- The September plan was to pause the robot's own navigation each session. That turned out to be unnecessary and was dropped: the robot's navigation stays running, idle, and nobody sends it goals.
- The robot's own localization is wrong in this room (13% of laser hits on its map), and its clock is about 50 hours behind with no time sync on its hotspot. So our side builds its own position tree and its own clock from the robot's data, and never uses the robot's.
- Every robot-side effect was checked in each run: the robot's navigation received 0 goals, and no command exceeded the speed clamp.

---

## Problems found and fixed on the physical robot

Each fix was verified on the robot, not only in code.

| Problem | Cause | Fix and evidence |
|---|---|---|
| **No connection at all** | Wrong DDS domain auto-detected, no route to the robot's DDS address, host firewall dropping its packets | All fixed on the lab machine (domain 42, a route, one firewall rule). |
| **Wi-Fi slowed to ~170 ms** | Our whole stack on the robot's network: ~1,400 discovery packets/s exchanged with its ~130 programs | Only one bridge process joins the robot's network; everything else runs on a private network. Back to ~8 ms. |
| **Localization lost on turns** | Laser timestamps ~60 ms late vs odometry | Bridge shifts laser stamps −60 ms. Turns in place went from 8–14% to 66–68% alignment. |
| **Start pose couldn't correct itself** | Initial pose given with zero uncertainty | Seed it with realistic spread: 45% → 92% alignment at START. |
| **Position jump of 0.6 m mid-leg; blur on every turn in place** | AMCL with a 190° front-only laser can't hold heading while spinning; tuning made it worse | Re-mapped the room in both directions, then switched to **scan-matching localization** (slam_toolbox) on that map. Turn test 51–73% vs 14–48%. Turn rate capped at 0.6 rad/s. |
| **No reliable warning when localization degrades** | The new localizer's own uncertainty number doesn't track real error | Added an **independent laser-alignment guard** that cancels the trial if the laser stops matching the map for 3 s. Never tripped in 11 trials (G5 trials 3–10 and G6); two single-second dips seen. |
| **Return to START stalled 25 s** | Each return hop began with a 180° turn where the controller dithered left/right | Return hops now arrive already facing the next hop. Returns 127–143 s, no stalls. |
| **Planner starved** | RViz using 545% CPU | Trials run without RViz. |
| **Wrong-turn retry gave no feedback** (operator's observation, G6) | The retry decision was asked from inside the dead end, facing the wall; a repeated wrong answer re-sent the same goal, so the robot didn't move | After a wrong turn the robot now backs out to the corner before the window reopens. Every decision is made from the junction, and every wrong answer visibly drives into the dead end. +10–14 s per wrong turn. Verified at C1 (twice) and C6. |

---

## Remaining steps, in order

| # | Step | Status | Details |
|---|---|---|---|
| 1 | EEG classifier bridge (G7) | ▶️ Next | Turn the classifier's LEFT/RIGHT + confidence into the coordinator's existing decision topic. First with recorded/simulated classifier output driving real trials, then live with a headset on the operator. |
| 2 | Written e-stop and session checklist | ⬜ Draft ready | `docs/hardware_session_checklist.md`: roles, when to press the e-stop, abort criteria, pre-session checks. Needs supervisor review. |
| 3 | Tuning | ⬜ Pending | 0.35 m/s top speed (about 30% shorter trials); stop on the tape instead of ~0.2 m short; replace the coordinator's old "relocalize from scratch" recovery with a plain stop on hardware; repeat the keepout-refusal part of G4. |
| 4 | Analysis script over the trial CSVs | ⬜ Pending | Accuracy, decision latency, wrong turns per corner, clearance. The CSV schema already has every field. |
| 5 | G8 physical EEG trials | ⛔ Blocked | IRB approval, then a short pilot. |

---

## Open risks and known gaps

- **Localization margin.** In the final setup the laser matches the map 77% of the time while moving (median), but the worst 10% of seconds drop to about 49%. The guard covers the failure case; if people stand near the corridor during sessions, re-check this.
- **Every stop is ~0.2 m short and ~10° off the tape** (Nav2 goal tolerance). Harmless for navigation, but participants see the robot stop slightly before the mark.
- **One AMCL position jump (0.6 m) was never root-caused.** No one was near the robot. AMCL is no longer used, and the jump hasn't recurred with the new localizer.
- **Wi-Fi is in the control loop.** If the link stalls the base stops (fails safe), but a stalled trial has to be aborted. Restarting our connection too quickly after stopping floods the link; the session script waits 30 s.
- **Session boundaries.** The robot's odometry resets when it reboots, so each session's start-up has to be told where the robot is parked. The session script does this; a new read-only check (`where_am_i.py`) finds the robot's spot if unsure.

---

## Where everything lives

| What | Path |
|---|---|
| Test log (every result above) | `tiago_ws/src/protocols/phase_test_protocols.md` |
| Hardware runbook and one-command session script | `tiago_bci_experiment/container_setup/hardware/README.md`, `hardware_session.sh` |
| Session / e-stop checklist (draft) | `tiago_ws/docs/hardware_session_checklist.md` |
| Coordinator | `tiago_bci_experiment/experiment_coordinator.py` |
| Trial CSV logs | `install/tiago_bci_experiment/share/tiago_bci_experiment/logs/trial_log_HW_*.csv` |
| Recorded runs (bags) and check tools | `tiago_ws/hardware_checks/` |
| Previous (simulation) report | `docs/supervisor_status_report/TIAGo_Status_Report_2026-09-25.md` |

---

*Hardware results are from the physical TIAGo-128c, 7–9 Nov 2026, with two people present and the e-stop manned. Simulation results are in the 25 Sep report.*
