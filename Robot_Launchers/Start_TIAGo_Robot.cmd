@echo off
rem Start_TIAGo_Robot.cmd -- one double-click robot + EEG session from the Windows decoder laptop (2026-12-02).
rem 1) (re)starts the robot session on the lab machine (newest map, your participant code) and checks localization;
rem 2) opens three panes: decoder, SSH tunnel + EEG bridge, operator keyboard terminal.
rem Lab side: src/tiago_bci_experiment/container_setup/hardware/easy_session.sh. Stop with Stop_TIAGo_Robot.cmd.
setlocal
rem Lab machine SSH login: set LAB_USER and LAB_HOST once (setx LAB_USER name, setx LAB_HOST address).
if not defined LAB_USER set "LAB_USER=LAB_USER"
if not defined LAB_HOST set "LAB_HOST=LAB_HOST"
set "LAB=%LAB_USER%@%LAB_HOST%"
set "HW=/home/%LAB_USER%/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware"
if not defined EEG_DIR set "EEG_DIR=%USERPROFILE%\Documents\GitHub\eegthingy-new"
if not exist "%EEG_DIR%\classifier\run.py" (
  echo Cannot find the decoder project at %EEG_DIR%
  echo Set EEG_DIR to your eegthingy-new folder and try again.
  pause
  exit /b 1
)

echo ============================================================
echo  TIAGo robot + EEG session
echo ============================================================
set "P="
set /p "P=Participant code [PILOT]: "
if "%P%"=="" set "P=PILOT"

set "R="
set /p "R=Restart the robot session now? Robot must be on the X facing C1 [Y/n]: "
if /i "%R%"=="n" (
  ssh %LAB% "%HW%/easy_session.sh status"
) else (
  ssh -t %LAB% "%HW%/easy_session.sh start %P%"
)
if errorlevel 1 (
  echo.
  echo Robot session NOT ready - read the message above. Nothing else was opened.
  pause
  exit /b 1
)

echo.
echo Opening: decoder ^| tunnel + bridge ^| operator terminal
echo Decoder answers: 1 = cap or 2 = fake EEG, Enter (port), 5 (MIRepNet) or 1 (EA + FB-CSP), 1 (calibration), 1 (saved model)
echo Raw EEG, decisions and the decoder output are saved as they happen in eegthingy-new\recordings\diagnostic-sessions
echo Operator keys: s start, l / r answer, c cancel, h home (mid-trial: c first, then h)
rem --online-headless: skips the first menu and turns on the decoder's crash-safe recorder (2026-12-14)
set "DEC=uv run python classifier/run.py --online-headless"
set "BRIDGE=ssh -t -o ExitOnForwardFailure=yes -R 8765:127.0.0.1:8765 %LAB% %HW%/run_bci_bridge.sh %P% --max-wrong 3"
set "OPER=ssh -t %LAB% %HW%/easy_session.sh operator"

where wt >nul 2>nul
if errorlevel 1 goto separate
wt -w new new-tab --title "A Decoder" --suppressApplicationTitle -d "%EEG_DIR%" powershell -NoExit -Command "%DEC%" ; split-pane -V --title "B Bridge %P%" --suppressApplicationTitle powershell -NoExit -Command "%BRIDGE%" ; split-pane -H --title "C Operator" --suppressApplicationTitle powershell -NoExit -Command "%OPER%"
goto done

:separate
rem No Windows Terminal: three separate windows instead.
start "A Decoder" /D "%EEG_DIR%" powershell -NoExit -Command "%DEC%"
start "B Bridge %P%" powershell -NoExit -Command "%BRIDGE%"
start "C Operator" powershell -NoExit -Command "%OPER%"

:done
echo.
echo Started. Bridge pane: wait for "connected to eegthingy" (it retries until the decoder streams).
echo When finished: double-click Stop_TIAGo_Robot.cmd
pause
