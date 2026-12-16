TIAGo robot launchers (Windows decoder laptop)
==============================================
Double-click these. Each one connects to the lab machine over SSH; the robot itself is never changed.
Full guide: docs\guide\README.md (start with getting-started.md and robot-session.md)

Usual order on a robot day:
  1. Drive_TIAGo_Keyboard.cmd  - drive the robot onto the X facing C1 (keys i , j l k; Ctrl+C to finish)
  2. Remap_TIAGo.cmd           - only if furniture moved: map refresh, then save (robot starts and ends on the X)
  3. Start_TIAGo_Robot.cmd     - robot session on the newest map + decoder, bridge and operator panes
  4. Stop_TIAGo_Robot.cmd      - stop everything, print the results table and copy the results
                                 files to ..\hardware_checks\analysis (git-ignored: never commit them, share privately)

Notes:
  - After a restart of the lab machine, someone must log in at its own screen first.
  - Never close the terminal window shown on the lab machine's screen: it ends the whole session.
  - Mid-trial, press c (cancel) before h (home) in the operator pane.
  - The decoder project is expected in Documents\GitHub\eegthingy-new (set EEG_DIR to change it).
  - The decoder starts with --online-headless: raw EEG, decisions and its console output are saved as they
    happen in eegthingy-new\recordings\diagnostic-sessions (that folder is not uploaded to GitHub).
