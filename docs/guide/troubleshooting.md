# Troubleshooting and questions

Each entry starts with what you see. Messages are quoted as the programs print them.

## Starting a session

**"container ... is not running", or "You need to run terminator in an X environment"**
The lab machine was restarted and nobody has logged in at its screen. Log in there once, then run the
command again.

**The container exits right after it starts (log: "Authorization required ... You need to run terminator in an X
environment"), although someone is logged in at the lab machine**
The desktop login was restarted, so an old display key file is still lying around. Since 18 Dec the scripts
pick the newest one by themselves. If it still happens, log out and back in at the lab machine's screen, then
run the launcher again.

**"Route to the robot is missing"**
The route resets on reboot or Wi-Fi reconnect. At the lab machine:
`sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev wlp130s0f0` (needs the sudo password; "File exists"
means it is already there).

**"robot 10.68.0.1 not answering"**
The robot is off or the lab machine hasn't joined its hotspot. Power the robot on, then
`nmcli connection up tiago-128-Hotspot`.

**`NOT READY`, or `READ:` is not "localized well"**
The robot isn't exactly on the X facing C1, or the room changed. Park it on the X and start again. If
furniture moved, [refresh the map](driving-and-maps.md#refresh-the-map).

**The session is suddenly gone and the robot is idle**
Someone closed the terminal window on the lab machine's own screen. That window is the container's main
program, so closing it stops everything. Start the session again, and leave that window open.

## During a trial

**`h` does nothing**
HOME only works when no trial is running. Press `c` first, then `h`.

**The operator terminal stops responding after a session restart**
Starting or stopping a session closes the operator terminal. Open it again
(`easy_session.sh operator`).

**`LOCALIZATION GUARD ... sending CANCEL`**
The laser stopped matching the map while the robot was driving. The trial was cancelled and the robot
stopped. Check localization at START before going on.

**`no laser scan for ... sending PAUSE`, then `PAUSED ...`**
Robot data stopped arriving (a Wi-Fi gap). The leg resumes by itself within 15 s once data and alignment
are back. If it ends in `not trusted ... robot kept still`, treat it as a cancelled trial.

**`Holding goal ...: localization not trusted`**
The departure gate keeps the robot still until localization looks good, for up to 10 s. Nothing to do
unless it ends in `not trusted ... robot kept still`; then treat it as a cancelled trial.

**`AUTO-RELOCALIZE ...: searching for the true pose`, then `result ... re-seeded`**
The robot lost its pose, stopped, and found it again from the laser. Watch that the next leg is on
track. `nothing sent` or `ambiguous` means it will time out: put the robot on the X and re-seed.

**`NO LASER` repeating while the robot stands still**
The laser stream stopped for good (20 Nov, after a Wi-Fi stall). No more trials: restart the robot,
then our side (`hardware_session.sh stop`, then start again).

**`Back-up into START: ... beside the START line` or `time limit`**
The reverse leg into START stopped early. Treat it as a cancelled trial; drive the robot onto the X and
re-seed.

**The robot heads for the tape**
Press the e-stop or stop it physically, then `c` in the operator terminal. See the
[safety rules](../reference/hardware_session_checklist.md).

## EEG

**Every channel shows railed at 100 % in the OpenBCI GUI**
Check reference (SRB) and ground (BIAS) first, then power-cycle the board and dongle, the channel
settings (gain x24, Normal, Bias on, SRB2 on), batteries and gel. Details:
[Check the signal](eeg-session.md#check-the-signal).

**The decoder output is stuck on one class (for example RIGHT at 100 %)**
Don't run trials. On 14 Dec this came from a railed amplifier. Check the signal, recalibrate, and repeat
the [60 s imagery check](eeg-session.md#the-60-s-imagery-check).

**"eegthingy not reachable ... retrying"**
The decoder isn't streaming yet or the tunnel is closed. Start pane A; the bridge connects by itself.

**"remote port forwarding failed for listen port 8765"**
An older tunnel still holds the port. Close the old bridge window (or wait about 1 min) and start the
bridge again.

**The bridge is connected but prints no `attempt` lines**
The decoder's confidence is below its 0.85 floor, so it abstains. Normal on fake EEG. With the cap, check
the electrodes and calibration; the operator answers with `l` / `r` meanwhile.

**`operator decides (keyboard l/r)`**
3 wrong decisions at this corner, or the decoder is stuck. Answer the correct turn with `l` or `r`.

**A port or board error when the decoder starts**
The cap isn't being read: the OpenBCI GUI is still open, the board is off, or the dongle was unplugged.
If the decoder runs in the container, plug the dongle in before the container starts.

## Map refresh

**People or chairs show up as walls on the new map**
Something moved during mapping. Redo the refresh with the room still (`r` at the save question).

## When something unexpected happens

1. Press the e-stop if anything moves unexpectedly. Pressing it is never wrong.
2. `c` in the operator terminal, and note the time, trial, corner and reason (e-stop presses are not
   logged automatically).
3. Nobody restarts until both people agree why it happened.
4. Look for the same symptom in the [test log](../protocols/phase_test_protocols.md).

## Questions

**Does anything on the robot need restoring after a session?**
No. The robot is never modified; `hardware_session.sh stop` ends everything of ours.

**Why does the robot reverse into START?**
Turning 180° on the X while facing the net confused the localizer (21 Nov). Backing up keeps the
corridor in the laser's view.

**Why must the room stay still?**
The robot finds its position by matching its laser to the map. People moving near the maze look like
walls that aren't on the map.

**Can I use RViz during a session?**
No. It starves the planner. Close it before trials.

**Why does the decoder abstain so often?**
It only votes above 0.85 confidence, and the coordinator only acts above 0.65. A wrong move costs more
than a repeated question.
