# Keys and menu answers

## Operator terminal (pane C)

Type the key, then Enter.

| Keys | Action |
|---|---|
| <kbd>s</kbd> | Start a trial (only from IDLE, and only once the keepout mask is loaded) |
| <kbd>l</kbd> | Decide LEFT at the current corner |
| <kbd>r</kbd> | Decide RIGHT at the current corner |
| <kbd>c</kbd> | Cancel the running trial; the robot stops |
| <kbd>h</kbd> | Return home to START (ignored while a trial runs: <kbd>c</kbd> first) |

## Keyboard driving

`Drive_TIAGo_Keyboard.cmd`, `easy_session.sh drive`, and the drive during a map refresh. Keep the window
focused; the robot stops shortly after you let go.

| Keys | Action |
|---|---|
| <kbd>i</kbd> | Forward |
| <kbd>,</kbd> | Back |
| <kbd>j</kbd> / <kbd>l</kbd> | Turn left / right on the spot |
| <kbd>k</kbd> | Stop |
| <kbd>Ctrl</kbd>+<kbd>C</kbd> | Finish driving |

## Map refresh, after the drive

| Keys | Action |
|---|---|
| <kbd>y</kbd> | Save as `hardware_room_v2_MMDD` |
| <kbd>r</kbd> | Redo the drive (robot back on the X first) |
| <kbd>n</kbd> | Discard |

## Decoder menu (pane A)

With `classifier/run.py --online-headless` the first menu is skipped. Check the numbers on screen: the
menu can change.

| Question | Cap on | Fake EEG |
|---|---|---|
| Device | `1` (USB, OpenBCI Cyton+Daisy) | `2` (Synthetic) |
| Serial port | Enter | Enter |
| Decoder | `5` (Foundation: MIRepNet) | `5` |
| Calibration | `1` (with calibration) | `1` |
| Model | `1` (newest saved model) | `1` |

`1` (EA + FB-CSP) at the decoder question is the classical alternative to MIRepNet.

## Start launcher questions

| Question | Answer |
|---|---|
| Participant code | `PILOT`, `S01`, `S02`, ... (Enter = `PILOT`); `TEST` for link tests |
| Restart the robot session? | yes if no session runs or the robot was moved; the robot must be on the X facing C1 |
