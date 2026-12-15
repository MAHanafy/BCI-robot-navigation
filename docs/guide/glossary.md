# Glossary

| Term | Meaning |
|---|---|
| **Abstain** | The decoder sends no vote because its confidence is below its floor (0.85) |
| **Alignment (score)** | Share of laser readings that land on a mapped wall, out of those that land on a wall or pass through one. Readings stopped short by clutter are left out |
| **Auto-relocalize** | The coordinator's automatic pose recovery: the robot stands still while the laser searches nearby poses, and re-seeds only on a clear match |
| **BCI** | Brain-computer interface: turns brain signals into commands |
| **BIAS** | The OpenBCI ground electrode |
| **Bridge (EEG)** | `eeg_ws_bridge.py`: turns the decoder's websocket votes into `/bci_decision` messages during decision windows |
| **Bridge (robot)** | `lab_bridge.py`: the only program on the robot's network. It copies the robot's sensor data to the lab network and sends back speed-limited drive commands |
| **C1-C6** | The six corners of the maze. Correct turns on the real maze: R, R, L, L, R, R |
| **Calibration** | The decoder's 30 s of alternating left/right imagery plus 30 s of rest, which adapts the model to this person today |
| **Check round** | `clean_trials.sh`: a scripted trial with planned wrong turns, a return, and a check at START |
| **Clean trials (5)** | Five check rounds in a row with no guard stop, no recovery move, no drift and a confident pose at START. Required on any day before participants |
| **Coordinator** | `experiment_coordinator`: runs a trial, opens decision windows, checks decisions, sends goals, writes the trial log |
| **Costmap** | Nav2's grid of where it is safe to drive. The keepout mask is one layer of it |
| **Cyton + Daisy** | The OpenBCI amplifier boards: 8 + 8 channels, 125 Hz, through a USB dongle |
| **Dead end** | `C1_WRONG` ...: where a wrong decision drives. The robot backs out and the decision is asked again |
| **Decision window** | The time a corner waits for LEFT or RIGHT |
| **Departure gate** | Keeps the robot still before each leg until alignment is good (up to 10 s) |
| **Domain 42 / 77** | ROS networks: 42 is the robot's own, 77 is our private lab network |
| **E-stop** | The emergency stop button. Pressing it is never wrong |
| **Fake EEG** | The decoder's synthetic board (device `2`), used for link tests without a cap |
| **Gate (G0-G8)** | A go/no-go test from the original test plan |
| **Green shell** | A lab shell on the private lab network, prompt `(TIAGO-LAB d77)` |
| **Guard** | `localization_guard.py`: pauses the robot when alignment stays low while it moves, or when laser scans stop |
| **Keepout mask** | An image aligned with the map. Nav2 never plans or drives into its forbidden area |
| **Localization** | The robot estimating where it is on the map from its laser |
| **Map refresh** | Re-mapping the room in the same frame, so the waypoints and corridor stay valid |
| **MIRepNet** | The foundation-model EEG decoder used in the experiment (in `eegthingy-new`) |
| **Motor imagery (MI)** | Imagining a movement (here, the left or right hand) without moving. It changes the 8-30 Hz rhythms over the motor cortex |
| **Nav2** | The ROS 2 navigation stack (planning and control) |
| **Operator terminal** | The keyboard decision terminal (`bci_decision_publisher`): `s`, `l`, `r`, `c`, `h` |
| **Railed** | An EEG channel stuck at the amplifier's limit. Usually poor contact, or reference/ground problems when every channel rails |
| **Re-seed** | Telling the localizer where the robot is (normally START) |
| **Results table** | `session_results.py` output: CSV plus a LaTeX table for the paper |
| **SRB** | The OpenBCI reference electrode |
| **The X** | START, taped on the floor. The robot parks there facing C1 |
| **Vote (4-of-5)** | The decoder's smoothed decision: at least 4 of the last 5 readings agree above the confidence floor |
| **Waypoint** | A named position: START, C1-C6, GOAL and the dead ends |

These descriptions explain the guide's terms; the test log and the paper use them the same way.
