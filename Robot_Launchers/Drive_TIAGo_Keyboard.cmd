@echo off
rem Drive_TIAGo_Keyboard.cmd -- drive the robot by keyboard from the decoder laptop (2026-12-02),
rem e.g. to put it on the X facing C1. Starts the robot link (navigation only, ~2 min) if no session is
rem running; refused while a trial is running (cancel it first with c in the operator terminal).
setlocal
rem Lab machine SSH login: set LAB_USER and LAB_HOST once (setx LAB_USER name, setx LAB_HOST address).
if not defined LAB_USER set "LAB_USER=LAB_USER"
if not defined LAB_HOST set "LAB_HOST=LAB_HOST"
set "LAB=%LAB_USER%@%LAB_HOST%"
set "HW=/home/%LAB_USER%/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware"
echo ============================================================
echo  TIAGo keyboard driving
echo ============================================================
echo Keys: i forward, , back, j / l turn on the spot, k stop. Ctrl+C when finished.
echo Keep this window focused; the robot stops shortly after you let go.
echo.
ssh -t %LAB% "%HW%/easy_session.sh drive"
echo.
echo Keyboard driving closed.
pause
