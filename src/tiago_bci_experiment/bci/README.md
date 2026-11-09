# Motor-imagery BCI for the TIAGo maze (G7 / G8)

`mi_bci.py`: OpenBCI Cyton + Daisy (16 ch, 125 Hz, gel cap) through BrainFlow,
CSP + shrinkage LDA, with confidence calibrated on held-out trials (Platt
scaling). Decisions go to `/bci_decision`, the same input the keyboard
terminal uses, so the coordinator and its 0.65 confidence gate are unchanged.
Runs in the `tiago-128-dev` container on the lab machine; nothing on the robot.
Data: `tiago_ws/bci_data/<subject>/` (raw EEG `.npz` with unix timestamps +
markers, and an events CSV per run on the same clock as the trial CSV).

## Electrodes

| Board | N1 | N2 | N3 | N4 | N5 | N6 | N7 | N8 |
|---|---|---|---|---|---|---|---|---|
| Cyton | FC3 | FC1 | C5 | C3 | C1 | CP3 | CP1 | Cz |
| Daisy | FC2 | FC4 | C2 | C4 | C6 | CP2 | CP4 | CPz |

SRB2 (reference) = left earlobe clip, BIAS = right earlobe clip.

## One subject session (run each command in a lab shell, `hardware_shell.sh`)

```bash
cd /home/user/exchange/tiago_ws/src/tiago_bci_experiment/bci
```
1. **Signal check** (10 s, subject relaxed, eyes open). Every channel `ok`; re-gel the others.
   ```bash
   python3 mi_bci.py check
   ```
2. **Calibration** (~12 min: 2 runs x 40 cues, SPACE starts each run, Escape stops and saves).
   ```bash
   python3 mi_bci.py calibrate --subject S01
   ```
3. **Train** (seconds). Wants `READ: usable` (cross-validated accuracy >= 65%); otherwise one more calibration run, then train again.
   ```bash
   python3 mi_bci.py train --subject S01
   ```
4. **Screen test, no robot** (~4 min, 20 cues with feedback). Wants `READ: GO for robot trials`.
   ```bash
   python3 mi_bci.py screen-test --subject S01
   ```
5. **Robot trials.** Start the robot side as usual (`hardware_session.sh experiment`), keep the keyboard
   decision terminal open as the operator's backup, then:
   ```bash
   python3 mi_bci.py robot --subject S01
   ```
   Operator types `s` (START) and `h` (HOME) in the keyboard terminal. In each decision window the
   subject sees the arrow for the correct turn (`--cue target`, default; `--cue free` lets the subject
   choose) and imagines that hand for 4 s. Below 0.65 confidence the coordinator ignores it and the
   subject tries again; after 6 unsure attempts the screen says "operator decides" (the operator then
   answers with `l`/`r`). Escape or Ctrl-C stops and saves.

## Testing without the headset

- `python3 mi_bci.py selftest`: synthetic mu-rhythm data. A lateralised signal must be learned, and
  pure noise must stay near chance with most decisions rejected by the gate.
- `--board synthetic` on any mode streams BrainFlow's synthetic board (use `--reject-uv 0` with
  `train`: its signals are large).
- `fake_coordinator_test.py` plays a coordinator on an unused ROS domain
  (`ROS_DOMAIN_ID=99`, no `lab_env.sh`) to test `robot` mode with no robot.

## USB dongle

Plug the OpenBCI dongle in **before** starting the container. A privileged container doesn't pick up USB
devices plugged in later: if `ls /dev/ttyUSB*` shows nothing in the container, the container needs a
restart (stop our robot session first).
