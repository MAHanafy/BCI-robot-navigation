# Driving and map refresh

## Drive the robot onto the X

About 5 min. The keyboard only moves the robot while our bridge runs, so the launcher starts the robot
link first if no session is running.

### With the launcher

1. Double-click **`Drive_TIAGo_Keyboard.cmd`**. If no session runs, it starts navigation first (about
   2 min). It refuses while a trial runs.
2. Drive with `i` (forward), `,` (back), `j` / `l` (turn on the spot), `k` (stop). Keep the window
   focused; the robot stops shortly after you let go.
3. Park on the X **facing C1**, then `Ctrl+C`.

### By hand

1. **Window 1, robot link and navigation** (about 2 min; it pauses 30 s on purpose before
   reconnecting to the robot):
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_session.sh nav"
   ```
   Wait for `=== Ready ===`. A low localization score is expected while the robot isn't on the X.
2. **Window 2, keyboard driving:**
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/easy_session.sh drive"
   ```
   Add `slow` after `drive` for 0.15 m/s.

If you're not sure where the robot is parked, `hardware_checks/where_am_i.py` tells you. A session can
also start from another taped point with `SEED_POINT=GOAL` (or `C3`, ...).

## Refresh the map

About 15 min. Do it for the first session of the day, or whenever furniture near the maze moved. The
refresh keeps the original map frame, so the waypoints, the corridor and the tape positions stay valid.

**The room must be still.** Anyone or anything that moves while you map is stored as a wall. Stay out
of the laser's view or stand still.

### With the launcher

1. Robot on the X, facing C1. Double-click **`Remap_TIAGo.cmd`**.
2. It starts mapping and opens slow keyboard driving. Drive every corridor **both ways**; stop about
   3 s and turn slowly at START and at every corner. Finish **on the X, facing C1** (5-10 min).
3. `Ctrl+C`, then answer:

   | Key | Does |
   |---|---|
   | `y` | save as `hardware_room_v2_MMDD` (`_2`, `_3` ... if the name is taken) |
   | `r` | redo: put the robot back on the X, the drive starts over |
   | `n` | discard, nothing saved |

4. The next Start uses the new map automatically (the newest complete map wins).

### By hand

1. **Window 1, start mapping** (robot on the X):
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/refresh_map.sh start"
   ```
   Done when it prints `Mapping continues from hardware_room_v2, robot assumed on START`.
   `Connection ... closed` afterwards is normal: mapping keeps running on the lab machine. To start
   over, put the robot back on the X and run the same command again.
2. **Window 2:** slow keyboard driving (`easy_session.sh drive slow`, as above) and drive the route.
3. **Window 1, save** with today's date:
   ```powershell
   ssh -t LAB_USER@LAB_HOST "~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/refresh_map.sh save hardware_room_v2_MMDD"
   ```
   Done when it prints `Saved hardware_room_v2_MMDD`. It also copies the waypoints and the corridor
   mask under the new name. A name that already exists is refused.

Then start a session on the new map and check that it reads `localized well`
([Start a session](robot-session.md#start-a-session)).

## Maps so far

| Map | Made |
|---|---|
| `hardware_room_v2_1214` | 14 Dec 2026, from the laptop with `Remap_TIAGo.cmd` (current) |
| `hardware_room_v2_1202` | 2 Dec 2026 |
| `hardware_room_v2_1120` | 20 Nov 2026 |
| `hardware_room_v2_1119` | 19 Nov 2026 (people moved during mapping; replaced the next day) |
| `hardware_room_v2` | base map all refreshes continue from |
| `hardware_room` | first mapping, 7-8 Nov 2026 (historical) |

Each map has a matching waypoints file and keepout mask under the same name. See
[Data and file locations](data-and-files.md#maps-and-corridor).
