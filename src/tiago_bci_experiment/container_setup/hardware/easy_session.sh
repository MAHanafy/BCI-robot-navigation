#!/usr/bin/env bash
#
# easy_session.sh -- one-command robot session for the EEG experiment (2026-12-02).
# Wraps hardware_session.sh / run_bci_bridge.sh so a session needs no typing beyond
# the participant code. Run on the lab machine's HOST, at its screen or over SSH
# (the laptop's Start_TIAGo_Robot.cmd / Stop_TIAGo_Robot.cmd call it).
#
#   easy_session.sh start [CODE]   (re)start the robot session on the newest map, tagged CODE
#                                  (default PILOT); robot must be on the X facing C1.
#                                  Exit 1 unless "localized well" and Ready.
#   easy_session.sh status         is a session running? participant, map, laser alignment
#   easy_session.sh operator       operator keyboard terminal (s / l / r / c / h)
#   easy_session.sh stop [CODE]    stop the bridge and everything of ours; results table for CODE
#
# MAP=hardware_room_v2_MMDD overrides the newest-map choice. The robot is never modified:
# everything runs in the tiago-128-dev container on this machine.
set -uo pipefail
HW="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
W="$(cd "$HW/../../../.." && pwd)"                       # tiago_ws on the host
C=tiago-128-dev
CW=/home/user/exchange/tiago_ws                           # tiago_ws in the container
CHW=$CW/src/tiago_bci_experiment/container_setup/hardware
CMD="${1:-status}"

code_ok() { [[ "$1" =~ ^[A-Za-z0-9_]+$ ]] || { echo "Participant code must be letters, digits or _ (e.g. PILOT, S01)"; exit 1; }; }
running() { [[ "$(docker inspect -f '{{.State.Running}}' $C 2>/dev/null)" == true ]]; }

# newest map that has its waypoints and corridor mask (a same-frame refresh copies both)
newest_map() {
  local y n
  for y in $(ls -t "$W"/src/config/maps/hardware_room_v2*.yaml 2>/dev/null); do
    n="$(basename "$y" .yaml)"
    [[ -f "$W/src/config/waypoints/${n}_waypoints.yaml" && -f "$W/src/config/keepout_masks/${n}_keepout_mask.yaml" ]] \
      && { echo "$n"; return 0; }
  done
  return 1
}

# launch line of the running experiment session ("" if none)
session_info() {
  running || return 0
  docker exec $C bash -c "pgrep -af '[e]xperiment.launch.py' | head -1" 2>/dev/null
}

case "$CMD" in
start)
  P="${2:-PILOT}"; code_ok "$P"
  MAPNAME="${MAP:-$(newest_map)}" || { echo "No complete map found in $W/src/config/maps"; exit 1; }
  echo "=== Robot session: participant $P, map $MAPNAME ==="
  echo "Robot must be on the X facing C1. Takes about 3 minutes; the robot does not move."
  LOG="$W/hw_easy_start.log"
  # a bridge left over from an earlier session must not send into this one
  running && docker exec $C bash -c "pkill -INT -f '[e]eg_ws_bridge.py'" 2>/dev/null && echo "Stopped an older EEG bridge."
  HW_MAZE_NAME="$MAPNAME" PARTICIPANT="$P" "$HW/hardware_session.sh" experiment 2>&1 | tee "$LOG" \
    | grep --line-buffered -E '^===|ok:|STOPPED|READ:|clutter left out|vs START|Route|sudo ip route'
  if grep -q 'READ: localized well' "$LOG" && grep -q '=== Ready ===' "$LOG"; then
    echo; echo "READY: participant $P on $MAPNAME. Next: decoder, bridge and operator terminal."
    exit 0
  fi
  echo; echo "NOT READY (full output: $LOG)."
  grep -q '=== Ready ===' "$LOG" && echo "The session is up but the robot is not localized well: put it exactly on the X facing C1 and start again."
  exit 1
  ;;
status)
  running || { echo "No session: container $C is not running."; exit 1; }
  line="$(docker exec $C bash -c "pgrep -af '[e]xperiment.launch.py' | head -1" 2>/dev/null)"
  [[ -n "$line" ]] || { echo "No experiment session running (start one with: $0 start CODE)."; exit 1; }
  echo "Session running: participant $(grep -oP 'participant_id:=\K\w+' <<<"$line"), map $(grep -oP 'map_version:=\K\w+' <<<"$line")"
  docker exec $C bash -c "tail -1 $CW/hw_guard.log 2>/dev/null | grep -oE 'align +[0-9]+\.\. *[0-9]+%.*state [A-Z_]+'" \
    | sed 's/^/Laser alignment: /'
  exit 0
  ;;
operator)
  running || { echo "Container $C is not running: start a session first ($0 start CODE)."; exit 1; }
  [[ -n "$(session_info)" ]] || echo "WARNING: no experiment session running; commands will go nowhere."
  exec docker exec -it $C bash -c "source $CHW/bci_lab_env.sh || exit 1; \
    exec ros2 run tiago_bci_experiment bci_decision_publisher --ros-args -p mode:=interactive"
  ;;
stop)
  P="${2:-}"; [[ -n "$P" ]] && code_ok "$P"
  running && docker exec $C bash -c "pkill -INT -f '[e]eg_ws_bridge.py'" 2>/dev/null && echo "EEG bridge stopped."
  "$HW/hardware_session.sh" stop
  if [[ -n "$P" ]]; then
    echo; echo "=== Results for $P ==="
    cd "$W" && python3 hardware_checks/analysis/session_results.py --participant "$P"
  fi
  ;;
*)
  sed -n '3,16p' "$0"; exit 1 ;;
esac
