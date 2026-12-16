@echo off
rem Stop_TIAGo_Robot.cmd -- end the robot session from the decoder laptop (2026-12-02):
rem stops the EEG bridge and everything of ours on the lab machine (the robot needs nothing restored),
rem prints the results table for the participant code, then copies the results files
rem (results_*.csv and results_*_table.tex) into this laptop's hardware_checks\analysis folder (2026-12-03).
rem The results files are git-ignored: this repository is public, so share them privately (2026-12-15).
setlocal
rem Lab machine SSH login: set LAB_USER and LAB_HOST once (setx LAB_USER name, setx LAB_HOST address).
if not defined LAB_USER set "LAB_USER=LAB_USER"
if not defined LAB_HOST set "LAB_HOST=LAB_HOST"
set "LAB=%LAB_USER%@%LAB_HOST%"
set "HW=/home/%LAB_USER%/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware"
set "RES=/home/%LAB_USER%/exchange/tiago_ws/hardware_checks/analysis"
set "DEST=%~dp0..\hardware_checks\analysis"
set "P="
set /p "P=Participant code for the results table [PILOT]: "
if "%P%"=="" set "P=PILOT"
ssh -t %LAB% "%HW%/easy_session.sh stop %P%"
echo.
echo Copying the results files to this laptop...
if not exist "%DEST%" mkdir "%DEST%"
scp -q -p "%LAB%:%RES%/results_*" "%DEST%"
if errorlevel 1 (
  echo Copy FAILED. The results are still on the lab machine in %RES%
) else (
  echo Copied to %DEST%
  echo They are kept out of GitHub (the repository is public). Share them privately, never commit them.
)
echo.
echo Session stopped. Close the decoder, bridge and operator panes (Ctrl+C).
pause
