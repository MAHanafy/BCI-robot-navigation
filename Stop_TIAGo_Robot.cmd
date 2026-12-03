@echo off
rem Stop_TIAGo_Robot.cmd -- end the robot session from the decoder laptop (2026-12-02):
rem stops the EEG bridge and everything of ours on the lab machine (the robot needs nothing restored),
rem then prints the results table for the participant code.
setlocal
set "LAB=LAB_USER@LAB_HOST"
set "HW=/home/LAB_USER/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware"
set "P="
set /p "P=Participant code for the results table [PILOT]: "
if "%P%"=="" set "P=PILOT"
ssh -t %LAB% "%HW%/easy_session.sh stop %P%"
echo.
echo Session stopped. Close the decoder, bridge and operator panes (Ctrl+C).
pause
