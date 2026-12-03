#!/usr/bin/env bash
#
# hardware_session.sh -- one command to bring up our side for the REAL
# robot. Run on the HOST (any terminal):
#
#   .../container_setup/hardware/hardware_session.sh nav          # localization + Nav2 only
#   .../container_setup/hardware/hardware_session.sh experiment   # + keepout servers + coordinator
#   .../container_setup/hardware/hardware_session.sh stop         # stop everything of ours
#
# What it does: checks the Wi-Fi route to the robot, stops any previous
# session of ours, starts hardware_nav.launch.py on the saved map
# (hardware_room) with AMCL starting at START, waits for it, runs the
# read-only localization check, and (experiment) starts the coordinator
# with the hardware maze. Logs: tiago_ws/hw_nav.log, tiago_ws/hw_experiment.log
# (readable by Claude too).
#
# The robot itself is never modified; only lab_bridge talks to it.
# Before running: robot powered, charger UNPLUGGED, robot parked on START.
set -o pipefail
MODE="${1:-nav}"
C=tiago-128-dev
W=/home/user/exchange/tiago_ws
HW=$W/src/tiago_bci_experiment/container_setup/hardware
# HW_MAZE_NAME picks the map version (default hardware_room_v2 since 2026-11-08,
# re-mapped in both directions). SEED_POINT = where the robot is parked (default START).
N="${HW_MAZE_NAME:-hardware_room_v2}"; SEED_POINT="${SEED_POINT:-START}"
# LOCALIZER=slam (default since 2026-11-08) or amcl.
LOCALIZER="${LOCALIZER:-slam}"
# PARTICIPANT=S01 tags the session's trial log and recording (default KEYBOARD_OPERATOR).
[[ -n "${PARTICIPANT:-}" && ! "$PARTICIPANT" =~ ^[A-Za-z0-9_]+$ ]] && { echo "PARTICIPANT must be a code like S01"; exit 1; }
MAP=$W/src/config/maps/$N.yaml
WPS=$W/src/config/waypoints/${N}_waypoints.yaml
MASK=$W/src/config/keepout_masks/${N}_keepout_mask.yaml
LAB="source /opt/pal/alum/setup.bash && source $W/install/setup.bash && source $HW/lab_env.sh >/dev/null"

die() { echo "STOPPED: $*" >&2; exit 1; }
dx()  { docker exec "$C" bash -lc "$1"; }

stop_all() {
  # Close the session recording first so the bag is finalized cleanly.
  docker exec "$C" bash -c "pkill -INT -f '[r]os2 bag record'" 2>/dev/null && sleep 3
  docker exec "$C" bash -c "pkill -INT -f '[e]xperiment.launch.py'; pkill -INT -f '[h]ardware_nav.launch.py'; \
    pkill -INT -f '[t]eleop_twist_keyboard'; pkill -INT -f '[b]ci_decision_publisher'; pkill -f '[l]ocalization_guard.py'" 2>/dev/null
  sleep 6
  docker exec "$C" bash -c "pkill -TERM -f '[l]ab_bridge.py'" 2>/dev/null
  # Wait before a new bridge joins the robot's network: reconnecting while the
  # robot still holds the old connection flooded the Wi-Fi (2026-11-08: ~650
  # packets/s, 250-650 ms round trip, no robot data) until a clean 30 s gap.
  sleep 30
  return 0
}

if [[ "$MODE" == stop ]]; then stop_all; echo "Stopped our session. The robot is untouched."; exit 0; fi
[[ "$MODE" == nav || "$MODE" == experiment ]] || die "usage: $0 nav|experiment|stop"

echo "=== 1. Network checks ==="
[[ "$(docker inspect -f '{{.State.Running}}' $C 2>/dev/null)" == true ]] || { DISPLAY=:0 XAUTHORITY="${XAUTHORITY:-$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* /run/user/$(id -u)/gdm/Xauthority 2>/dev/null | head -1)}" xhost +local:root >/dev/null 2>&1; docker start $C >/dev/null; sleep 3; }
if [[ "$(ip route get 10.68.0.1 | grep -o 'dev [^ ]*' | cut -d' ' -f2)" != wlp130s0f0 ]]; then
  echo "  Route to the robot is missing. Run this, then re-run this script:"
  echo "    sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev wlp130s0f0"
  exit 1
fi
ping -c 2 -W 1 -I wlp130s0f0 10.68.0.1 >/dev/null 2>&1 || die "robot 10.68.0.1 not answering (powered on? hotspot joined?)"
echo "  ok: robot reachable over Wi-Fi"

echo "=== 2. Stopping any previous session of ours ==="
stop_all

echo "=== 3. Localization + Nav2 (private lab network, speed cap 0.25 m/s) ==="
docker exec -d "$C" bash -lc "$LAB && export DISPLAY=:0 && ros2 launch $W/src/launch/hardware_nav.launch.py map:=$MAP waypoints_file:=$WPS localizer:=$LOCALIZER > $W/hw_nav.log 2>&1"
for i in $(seq 1 40); do
  sleep 3
  dx "grep -q 'lifecycle_manager_navigation.*Managed nodes are active' $W/hw_nav.log" && break
  dx "grep -qE 'RuntimeError|Caught exception' $W/hw_nav.log" && { dx "grep -E 'RuntimeError|Caught exception' $W/hw_nav.log"; die "navigation failed to start (see hw_nav.log)"; }
  (( i == 40 )) && die "navigation not up after 120 s (see tiago_ws/hw_nav.log)"
done
echo "  ok: navigation up"
dx "grep -E 'hardware_nav\]' $W/hw_nav.log | sed -E 's/.*\[hardware_nav\] //' | cut -c1-240"

echo "=== 4. Settling localization at START, then checking it ==="
docker exec -e HW_MAZE_NAME=$N -e SEED_POINT=$SEED_POINT "$C" bash -lc "sleep 8; bash $HW/seed_start_pose.sh" | grep -E 'pose|AMCL|laser|vs |READ'

if [[ "$MODE" == experiment ]]; then
  echo "=== 5. Experiment (keepout servers + coordinator, hardware maze) ==="
  docker exec -d "$C" bash -lc "$LAB && ros2 launch tiago_bci_experiment experiment.launch.py nav_namespace:=lab \
    waypoints_file:=$WPS mask_yaml_file:=$MASK map_version:=$N $( [ "$LOCALIZER" = slam ] && echo hw_abort_std_m:=1.5 ) decision_timeout_sec:=999999.0 \
    session_id:=HW_\$(date +%Y%m%d_%H%M)_${PARTICIPANT:-KEYBOARD_OPERATOR} participant_id:=${PARTICIPANT:-KEYBOARD_OPERATOR} > $W/hw_experiment.log 2>&1"
  for i in $(seq 1 20); do
    sleep 3
    dx "grep -q 'Keepout mask received' $W/hw_experiment.log" && break
    (( i == 20 )) && die "coordinator did not receive the keepout mask (see hw_experiment.log)"
  done
  echo "  ok: coordinator up, keepout mask received"
  docker exec -d "$C" bash -lc "$LAB && python3 -u $HW/localization_guard.py > $W/hw_guard.log 2>&1"
  echo "  ok: laser-alignment guard running (log tiago_ws/hw_guard.log)"
  # Record every experiment session (robot path, laser, plans, states, decisions):
  # the paper's path figures and the clearance analysis need it. RECORD=0 skips it.
  if [[ "${RECORD:-1}" == 1 ]]; then
    BAG=session_$(date +%Y%m%d_%H%M%S)_${PARTICIPANT:-KEYBOARD_OPERATOR}
    docker exec -d "$C" bash -lc "$LAB && mkdir -p $W/hardware_checks/bags && cd $W/hardware_checks/bags && \
      exec ros2 bag record -o $BAG /lab/tf /lab/tf_static /scan_raw /lab/plan /lab/amcl_pose \
      /mobile_base_controller/odom /lab/cmd_vel /experiment/state /experiment/cmd /bci_decision > $W/hw_bag.log 2>&1"
    sleep 4
    dx "grep -q 'Listening for topics\|Recording' $W/hw_bag.log" && echo "  ok: recording session to tiago_ws/hardware_checks/bags/$BAG" \
      || echo "  WARNING: session recording did not start (see tiago_ws/hw_bag.log)"
  fi
fi

echo
echo "=== Ready ==="
echo "Drive by keyboard (in a lab shell: .../hardware/hardware_shell.sh):"
echo "  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/lab/cmd_vel -p speed:=0.2 -p turn:=0.6"
echo "Live localization score (lab shell):"
echo "  python3 $HW/localization_monitor.py"
[[ "$MODE" == experiment ]] && echo "Decision terminal (lab shell):" && \
  echo "  ros2 run tiago_bci_experiment bci_decision_publisher --ros-args -p mode:=interactive"
echo "Stop everything: $0 stop"
