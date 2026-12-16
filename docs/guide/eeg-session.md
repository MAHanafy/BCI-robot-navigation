# EEG sessions

The decoder runs on the Windows laptop (MIRepNet in `eegthingy-new`). Its votes travel through an SSH
tunnel to the EEG bridge on the lab machine, which sends one decision per corner to the robot. The
operator keeps the keyboard terminal open as a backup.

Start the robot session first: [Running a robot session](robot-session.md#start-a-session).

## Before any participant: link test with fake EEG

About 10 min, no cap needed. Proves laptop → lab machine → robot.

1. **Pane A, decoder:**
   ```powershell
   cd $HOME\Documents\GitHub\eegthingy-new; uv run python classifier/run.py --online-headless
   ```
   Answer `2` (Synthetic) → `5` (Foundation: MIRepNet; check the number, the menu can change) → `1`
   (with calibration) → `1` (newest saved model). Let both 30 s calibration phases run.
2. **Pane B, tunnel and bridge** (code `TEST` keeps this out of the participant data):
   ```powershell
   ssh -t -R 8765:127.0.0.1:8765 LAB_USER@LAB_HOST ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/run_bci_bridge.sh TEST --max-wrong 3
   ```
   Good: `connected to eegthingy at ws://127.0.0.1:8765`.
3. **Pane C:** `s` + Enter. The bridge prints `C1: window open, target RIGHT`.
4. On fake EEG the decoder's confidence stays about 0.5-0.7, below its 0.85 floor, so it abstains and
   the bridge sends nothing. That is correct. Answer `l` or `r` in pane C; the robot acting on it
   proves the decision topic reaches the robot.
5. `c` + Enter, then `h` + Enter. `Ctrl+C` in panes A and B.

## Put on the cap

About 15-20 min.

1. Gel the 15 decoder electrodes **Cz, Pz, C3, C4, T5, T6, Fz, F7, F8, F3, F4, T3, T4, P3, P4**, plus
   reference (SRB) and ground (BIAS). C3, Cz and C4 matter most.
2. OpenBCI dongle in the laptop, board switched on.

## Check the signal

About 2 min, every session. On 14 Dec all 16 channels were railed and every EEG result that day was
invalid.

1. Open the **OpenBCI GUI** and start the board. Wait about 20 s for the filters to settle.
2. Good: railed % near 0 on every channel, tens of µV, blinks visible on Fz, F3 and F4.
3. If **every channel rails at once**, check in this order:
   1. reference (SRB) and ground (BIAS) clips: seated, gelled, and SRB reaching both the Cyton and the
      Daisy board;
   2. power-cycle the board and the dongle;
   3. channel settings: gain x24, Normal, Bias on, SRB2 on;
   4. batteries;
   5. gel and impedance, channel by channel.
4. **Close the OpenBCI GUI.** Only one program can use the board at a time.

## Start the decoder

With the launcher, pane A is already in `eegthingy-new` and started with `--online-headless`. By hand,
use the command from the link test.

1. Answer `1` (USB, cap) → Enter (serial port) → `5` (MIRepNet) → `1` (with calibration) → `1`
   (newest model). A port or board error here means the cap isn't being read.
2. **Calibration 1/2 (30 s):** the participant imagines left- and right-hand movements, alternating.
3. **Calibration 2/2 (30 s):** the participant relaxes and imagines nothing.

Raw EEG, decisions and the decoder's console are saved as they happen in
`eegthingy-new\recordings\diagnostic-sessions\<time>_online_headless_interactive\`. They survive
closing the window or a crash.

## The 60 s imagery check

Before the first trial, every session. Rest 20 s, RIGHT hand 20 s, LEFT hand 20 s.

- Good: pane A switches between `1` (LEFT) and `2` (RIGHT) with the imagery.
- If it stays on one class (14 Dec: RIGHT at 100 % for 4 min), don't start trials. Check the signal
  again, then recalibrate.
- If the signal is clean but decoding is still poor, record training data for this wearer and
  fine-tune MIRepNet before trying again (`main.py` → 1, then `main.py` → 4 → 4; see the
  [test log](../protocols/phase_test_protocols.md), 14 Dec).

## Live trials

1. **Pane B:** the bridge with the participant code (the launcher does this for you):
   ```powershell
   ssh -t -R 8765:127.0.0.1:8765 LAB_USER@LAB_HOST ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/run_bci_bridge.sh PILOT --max-wrong 3
   ```
   It retries until the decoder streams, so the order of A and B doesn't matter.
2. **Pane C:** `s` + Enter. The robot stops at each corner and the bridge sends the participant's
   decision.
3. After a wrong decision the bridge waits for the decoder's vote to reset before it sends again
   ("waiting for a new decision").
4. After **3 wrong decisions at one corner** the bridge prints `operator decides`. Answer with `l` or
   `r` in pane C.
5. At the end of a trial, `h` returns home. To stop early: `c`, then `h`.

Between trials, follow [Between trials](robot-session.md#between-trials). Each decision is logged to
`bci_data/<code>/eegthingy_<time>_events.csv` on the lab machine.

## Afterwards

`Ctrl+C` in panes A, B and C, then `Stop_TIAGo_Robot.cmd`. See
[End of session](robot-session.md#end-of-session).

How the bridge chooses which vote to send, the retry limits, and the older `mi_bci.py` baseline are
described in the [EEG guide](../reference/eeg_bci_guide.md).
