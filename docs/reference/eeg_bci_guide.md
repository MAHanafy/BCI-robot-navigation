# Motor-imagery BCI for the TIAGo maze (G7 / G8)

## eegthingy decoder (used for the experiment)

eegthingy (Saykhun's decoder; private repository, ask the maintainers for access) is the source of truth for the montage, calibration
and classifier. Its online decoder broadcasts the smoother state over a websocket every 0.2 s.
`eeg_ws_bridge.py` acts the way eegthingy's own robot controller does (the system its ablation study
validates): it forwards the 4-of-5 vote (`smoothed.decision`, not the dwell-gated `final`) to
`/bci_decision`, takes the first vote that arrives while the decision window is open, and sends one
decision per imagery episode.

1. Start the robot side and the keyboard terminal as usual (operator backup).
2. Start eegthingy's online decoder (`uv run python classifier/run.py --online-headless`, or the SBC binary) and do its
   calibration. Set eegthingy's `WS_HOST` to the address the bridge connects to, not `0.0.0.0`.
3. In a lab shell (needs `python3 -m pip install websockets` in the container once):
   ```bash
   python3 eeg_ws_bridge.py --subject S01 --ws ws://<eegthingy host>:8765
   ```
   Each sent decision is logged with its outcome (`correct`, `wrong`, `rejected`) to
   `bci_data/S01/eegthingy_<time>_events.csv`. Imagery started before the robot stops counts, as in
   eegthingy; `--min-windows 15` instead keeps all EEG recorded before the window opened out of the vote,
   at about 3 s of extra latency (a departure from the validated system).

### Robot session with the decoder laptop (Windows), step by step

On the **lab machine** (host shell), robot on, area clear, e-stop manned:
```bash
PARTICIPANT=S01 ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh experiment
```
This starts navigation, the coordinator (trial log tagged `S01`), the safety guard and the
session recording (`hardware_checks/bags/session_<time>_S01`). Keep the keyboard terminal open
as the operator's backup (`hardware_session.sh` prints the command).

On the **decoder laptop** (same network as the lab machine):
1. Start the decoder (eegthingy `classifier/run.py --online-headless`, or BCI Studio / MIRepNet) so it
   streams on the laptop's port 8765.
2. Either let **BCI Studio** connect (settings in `container_setup/hardware/bci_lab_env.sh`: container
   `tiago-128-dev`, workspace `/home/user/exchange/tiago_ws`, ROS setup = that file, domain 77), **or** by hand:
   ```bash
   ssh -t -R 8765:127.0.0.1:8765 LAB_USER@<lab machine IP> ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/run_bci_bridge.sh S01
   ```
   The tunnel makes the laptop's decoder appear on the lab machine's port 8765; the bridge runs on
   the lab network (domain 77) and refuses to start if the robot link isn't ready.
3. Start trials from the keyboard terminal (`s`), `h` to return home between trials (mid-trial: `c`, then `h`).

After the session: `hardware_session.sh stop`, then
`python3 hardware_checks/analysis/session_results.py --participant S01` for the results table.

### Retry limits (both `eeg_ws_bridge.py` and `mi_bci.py robot`)

1. **Fresh decision after a mistake** (bridge): after a wrong turn the bridge waits until the
   decoder's vote resets (`decision` 0) before it sends again, so a stuck or leftover vote is
   never re-sent automatically. The window line prints "waiting for a new decision".
2. **Operator after 3 wrong at one corner** (`--max-wrong 3`, 0 = no limit): the program stops
   sending at that corner and prints "operator decides"; answer with `l`/`r` in the keyboard
   terminal. Logged as outcome `max_wrong` in the events CSV.

Corner tracking follows every accepted decision, including the operator's, so targets stay
correct after a handover.

## mi_bci.py (earlier baseline)

The electrode table below is the motor-strip montage this baseline was written for, not the one the
experiment uses (see eegthingy's `config.py`).

`mi_bci.py`: OpenBCI Cyton + Daisy (16 ch, 125 Hz, gel cap) through BrainFlow,
CSP + shrinkage LDA, with confidence calibrated on held-out trials (Platt
scaling). Decisions go to `/bci_decision`, the same input the keyboard
terminal uses, so the coordinator and its 0.65 confidence gate are unchanged.
Runs in the `tiago-128-dev` container on the lab machine; nothing on the robot.
Data: `tiago_ws/bci_data/<subject>/` (raw EEG `.npz` with unix timestamps +
markers, and an events CSV per run on the same clock as the trial CSV).

## Electrodes

**For the experiment (eegthingy / MIRepNet decoder): 15 standard 10-20 positions**, from
eegthingy's `config.py` (`EEG_CHANNELS_TARGETS`): Cz, Pz, C3, C4, T5, T6, Fz, F7, F8, F3, F4, T3, T4,
P3, P4. eegthingy is the source of truth; check its `config.py` if it has changed.

### Decoder start-up and calibration (eegthingy `classifier/run.py`, about 5 min)

0. First check the signal in the OpenBCI GUI (railed % near 0 on every channel, blinks visible on
   Fz/F3/F4), then **close the GUI**. 14 Dec: all 16 channels railed at 100 % and the decoder output froze
   (see the test log). Start the decoder on the laptop with
   `cd $HOME\Documents\GitHub\eegthingy-new; uv run python classifier/run.py --online-headless`
   (skips the mode menu = Online, headless, and turns on the crash-safe recorder: raw EEG, decisions,
   console and events go to `recordings\diagnostic-sessions\<time>_online_headless_interactive\`, git-ignored).
1. Device: `1` (USB, OpenBCI Cyton+Daisy); `2` is BrainFlow's synthetic board (connection test without the cap).
2. Decoder: the "Foundation: MIRepNet" line (`5` in the 20 Nov menu; check the number, the menu can change),
   then `1` (with unlabeled calibration). Uses `mirepnet_pipeline/weights/MIRepNet_finetuned.pth` if present.
3. Model: pick a saved model from the list (`1` = newest), or `t` to train from eegthingy's `data/`
   (`*_mi_raw.fif`, earlier subjects).
4. Live calibration 1/2 (30 s): the participant imagines the movements, alternating left and right hand
   (aligns the model to this person today).
5. Live calibration 2/2 (30 s): the participant relaxes and imagines nothing (sets the neutral point).

Then it streams its vote every 0.2 s on port 8765. The decoder has its own confidence floor (0.85,
`CONF_FLOOR`) before the coordinator's 0.65 gate.

### Older baseline montage (mi_bci.py only, not used for the experiment)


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

- **Link test with the real decoder on fake EEG (2 Dec 2026):** decoder device `2` (Synthetic), bridge
  subject `TEST`, then `s` in the operator terminal. After calibration MIRepNet's confidence on synthetic
  EEG is 0.5-0.7, below `CONF_FLOOR` 0.85, so every reading abstains (`decision` 0) and the bridge sends
  nothing: correct behaviour (the 20 Nov "100% confidence on noise" no longer shows). The link is proven by
  `connected to eegthingy`, `C1: window open` in the bridge, and the robot acting on `l`/`r` sent on the same
  `/bci_decision` topic. Steps: [EEG sessions](../guide/eeg-session.md#before-any-participant-link-test-with-fake-eeg) in the user guide.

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

## mi_bci.py: program modes, classifier and data format

Moved here from the top-level README on 15 Dec 2026. Setup on any computer with Python 3.10+:
`python3 -m pip install numpy scipy brainflow pyyaml`, then `python3 mi_bci.py selftest` (prints `PASS`;
no headset needed).

| Mode | What it does |
|---|---|
| `check` | 10 s recording; flags railed, flat or noisy channels |
| `calibrate` | Shows the cues full screen and records EEG + markers |
| `train` | Trains the classifier on all calibration runs; prints cross-validated accuracy |
| `screen-test` | Online decisions with feedback, no robot. Gate for robot trials (>= 65 %) |
| `robot` | Listens to the coordinator; in each decision window shows the cue, classifies, sends the decision |
| `selftest` | Synthetic-data check of the whole pipeline |

`--board synthetic` runs any streaming mode without a headset; `--headless` prints cues instead of
opening a window.

Classifier: band-pass 8-30 Hz (Butterworth, order 4, zero phase); epoch 0.5-3.5 s after cue onset
(375 samples x 16 channels); CSP with 3 filter pairs → log-variance features; shrinkage LDA; Platt
scaling fitted on cross-validated outputs, so the confidence is honest (without it, chance-level data
passed the 0.65 gate 92 % of the time; with it, 5-8 %).

To swap the classifier, replace the `CSPLDA` class with one that has:

| Method | Input → output |
|---|---|
| `fit(X, y)` | `X`: trials x 16 channels x 375 samples (band-passed, µV); `y`: 0 = LEFT, 1 = RIGHT |
| `p_right(X)` | same `X` shape → probability of RIGHT for each trial |
| `save(path)` / `load(path)` | store and restore the trained model (one file per subject) |

If the model needs other preprocessing, change `epoch_at()` / `BAND` / `WIN` with it, so training and
online use stay identical. Keep Platt scaling (or your own calibration), and report cross-validated
accuracy with `train` so results are comparable.

Each run saves `bci_data/<subject>/<mode>_<YYYYmmdd_HHMMSS>.npz`:

| Key | Meaning |
|---|---|
| `data` | BrainFlow array, rows = board channels, columns = samples |
| `eeg_rows` | which rows are the 16 EEG channels (µV) |
| `ts_row` | row with Unix timestamps (same clock as the trial CSV) |
| `mk_row` | event markers: 3 fixation, 1 LEFT cue, 2 RIGHT cue, 9 imagery end, 11/12/13 robot-window cue (LEFT/RIGHT/free) |
| `fs`, `labels`, `board_id` | sampling rate, channel names, BrainFlow board id |

Plus `<mode>_<time>_events.csv`, one row per cue or decision (target, decoded direction, confidence,
whether it was sent, outcome).
