# System architecture

How the parts of the TIAGo BCI maze fit together, and why. For running sessions, see the
[user guide](guide/README.md); for every robot-side file and default, the [robot runbook](reference/robot_runbook.md).

## Design principles

1. **The robot is never modified.** Nothing is copied to it, none of its software is stopped, and no
   command goes to its own navigation. All our software runs on a lab workstation.
2. **One door to the robot.** Only `lab_bridge` joins the robot's ROS network (domain 42). Everything
   else runs on a private lab network (domain 77) under the `/lab` namespace.
3. **The corridor is software.** A keepout mask in both Nav2 costmaps bounds the robot; the tape on the
   floor is only a cue for people.
4. **Unreliable input is expected.** Confidence gates, retries, dead ends with back-out, an operator
   handover, and localization checks before and during every leg.

## Components

```mermaid
flowchart TB
  subgraph Laptop["Decoder laptop (Windows)"]
    EEG["OpenBCI Cyton+Daisy<br/>16 ch, 125 Hz"] --> DEC["MIRepNet decoder<br/>eegthingy-new"]
    L["Robot_Launchers<br/>Start / Stop / Drive / Remap"]
  end
  subgraph Lab["Lab machine: container tiago-128-dev, domain 77 (/lab)"]
    BR["EEG bridge<br/>eeg_ws_bridge.py"] --> CO["Experiment coordinator"]
    OP["Operator terminal<br/>s l r c h"] --> CO
    CO --> NAV["Nav2 + keepout mask"]
    LOC["slam_toolbox localization<br/>+ laser odometry"] --> NAV
    GU["Laser-alignment guard"] --> CO
    NAV --> LB["lab_bridge"]
  end
  subgraph Robot["TIAGo-128c (unchanged), domain 42"]
    S["Laser, odometry, transforms"]
    MUX["Velocity mux<br/>joystick always wins"]
  end
  DEC -- "websocket over SSH tunnel :8765" --> BR
  L -- SSH --> Lab
  S --> LB
  LB -- "/lab/tf, /scan_raw, /lab/clock" --> LOC
  LB -- "speed-limited /cmd_vel" --> MUX
```

| Component | Where | Role |
|---|---|---|
| `lab_bridge.py` | lab, domains 42 + 77 | Copies sensor data and transforms to `/lab`, drops the robot's own localization, provides a robot-time clock, clamps and forwards drive commands |
| Localization | lab | slam_toolbox scan matching on the map's pose graph (strict profile), laser odometry instead of wheel odometry |
| Nav2 + keepout | lab | Planner and controller, both reading the keepout mask |
| `experiment_coordinator` | lab | Trial state machine, decision validation, goals, trial log, departure gate, auto-relocalize, steered reverse into START |
| `localization_guard.py` | lab | Pauses legs when the laser stops matching the map or scans stop |
| `bci_decision_publisher` | lab | Operator keyboard terminal |
| `eeg_ws_bridge.py` | lab | Forwards one decoder vote per corner; fresh-vote rule; operator after 3 wrong |
| MIRepNet decoder | laptop | Online decoding with live calibration, crash-safe recorder |
| `easy_session.sh`, launchers | lab, laptop | One-command start, stop, drive and remap |

## Why two networks

With our whole stack on the robot's network, discovery traffic with its ~130 programs pushed the Wi-Fi
round trip from about 3 ms to 170 ms. With only the bridge on it, about 8 ms. The robot's own
localization is also wrong in the maze room, and its clock is about 50 h behind, so we run a private
pose tree and clock that the robot's never touch.

## Decision path

```mermaid
sequenceDiagram
  participant P as Participant
  participant D as Decoder (laptop)
  participant B as EEG bridge
  participant C as Coordinator
  participant R as Robot
  C->>R: drive to corner, settle
  C->>B: window open (corner, target)
  P->>D: motor imagery
  D->>B: 4-of-5 vote, confidence >= 0.85
  B->>C: /bci_decision {decision, confidence, timestamp}
  C->>C: accept if confidence >= 0.65 and after window opened
  alt correct
    C->>R: next corner (or GOAL)
  else wrong
    C->>R: dead end, back out, ask again
  end
  Note over B,C: after 3 wrong at one corner the operator answers l / r
```

## Trial state machine

```mermaid
stateDiagram-v2
  [*] --> IDLE
  IDLE --> NAVIGATING_TO_DECISION_POINT: START (mask received)
  NAVIGATING_TO_DECISION_POINT --> SETTLING_AT_DECISION_POINT
  SETTLING_AT_DECISION_POINT --> WAITING_FOR_DECISION
  WAITING_FOR_DECISION --> VALIDATING_INPUT
  VALIDATING_INPUT --> WAITING_FOR_DECISION: rejected
  VALIDATING_INPUT --> NAVIGATING_TO_DECISION_POINT: correct, more corners
  VALIDATING_INPUT --> NAVIGATING_WRONG_BRANCH: wrong
  NAVIGATING_WRONG_BRANCH --> WAITING_FOR_DECISION: back out, retry
  VALIDATING_INPUT --> NAVIGATING_TO_GOAL: correct at last corner
  NAVIGATING_TO_GOAL --> TRIAL_COMPLETE
  TRIAL_COMPLETE --> RETURNING_TO_START: HOME
  RETURNING_TO_START --> IDLE
  NAVIGATING_TO_DECISION_POINT --> ABORTED: CANCEL / not trusted
  ABORTED --> RETURNING_TO_START: HOME
```

The full state machine, with timeouts and recovery states, is in the
[package reference](reference/package_reference.md#coordinator-state-machine-six-corner-mode).

## Safety layers

| Layer | What it does |
|---|---|
| Keepout mask | Planner and controller never cross the corridor edge; a cost ramp keeps the robot off it |
| Mask check | The coordinator refuses START until the mask is received and matches |
| Speed limits | 0.25 m/s, 0.6 rad/s driving, 0.3 rad/s turning in place; `lab_bridge` clamps again |
| Departure gate | No leg starts until alignment is good |
| Guard | Pauses a moving robot when alignment drops or scans stop |
| Auto-relocalize | Recovers a lost pose only on a clear match |
| Robot base | Stops by itself if commands stop for 0.5 s; joystick always overrides |
| People | Safety observer with the e-stop; [safety rules](reference/hardware_session_checklist.md) |
