@echo off
rem Remap_TIAGo.cmd -- map refresh from the decoder laptop (2026-12-02): starts mapping with the robot on
rem the X, opens slow keyboard driving, and when you press Ctrl+C asks to save (y), redo (r) or discard (n).
rem Saves as hardware_room_v2_MMDD (today's date; _2, _3 ... if taken) and stops mapping.
rem Start_TIAGo_Robot.cmd then uses the new map automatically.
setlocal
set "LAB=LAB_USER@LAB_HOST"
set "HW=/home/LAB_USER/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware"
ssh -t %LAB% "%HW%/easy_session.sh remap"
echo.
pause
