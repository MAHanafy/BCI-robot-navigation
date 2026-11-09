#!/usr/bin/env bash
#
# run_six_corner_keyboard.sh — bring up the six-corner maze stack
# (six_corner_maze_map, multi-decision coordinator mode, default AMCL),
# then hand control to YOU at a keyboard, instead of the mock BCI.
#
# This does the same steps 1-5 as run_six_corner_demo.sh (container
# restart, Gazebo/Nav2/AMCL, AMCL tuning override, initial pose,
# experiment coordinator), then drops you into an interactive terminal
# where you type the BCI's decisions yourself.
#
# Usage:
#   ./run_six_corner_keyboard.sh [--session-id ID] [--amcl-likelihood-max-dist N]
#
# Once it prints "=== Ready for keyboard input ===", run the printed
# `docker exec -it ...` command yourself in a terminal (it needs a real
# TTY, so this script can't just exec it for you if it's not itself
# running in an interactive terminal). In that terminal:
#   's' or 'start'   -> begin a new trial (robot heads for C1)
#   'l' / 'r'        -> answer the decision window at each corner
#   'low'            -> send a deliberately low-confidence LEFT (tests rejection)
#   'c' or 'cancel'  -> abort the current trial
#   'h' or 'home'    -> return to START corner by corner (~4 min); wait for
#                       "Robot is back at START" before the next 's'
#   'q'              -> quit
# You can run as many trials as you want in one session -- after a
# trial completes (or aborts), the coordinator returns to IDLE and 's'
# starts a fresh one. Each trial's row(s) land in the same CSV
# (session_id below), under tiago_ws/install/tiago_bci_experiment/share/
# tiago_bci_experiment/logs/.
#
set -uo pipefail

CONTAINER="tiago-128-dev"
WS_HOST="/home/user/exchange/tiago_ws"
SESSION_ID="SIXCORNER_KEYBOARD"
PARTICIPANT_ID="DEMO_SUBJECT"
AMCL_LIKELIHOOD_MAX_DIST=2.5

while [[ $# -gt 0 ]]; do
  case "$1" in
    --session-id) SESSION_ID="$2"; shift 2 ;;
    --amcl-likelihood-max-dist) AMCL_LIKELIHOOD_MAX_DIST="$2"; shift 2 ;;
    *) echo "Unknown argument: $1" >&2; exit 1 ;;
  esac
done

dexec()  { docker exec "$CONTAINER" bash -lc "$1"; }
dexecd() { docker exec -d "$CONTAINER" bash -lc "$1"; }
SRC_ENV='source /opt/pal/alum/setup.bash && source '"${WS_HOST}"'/install/setup.bash'

fail() { echo "FAILED: $1" >&2; exit 1; }

wait_for() {
  local desc="$1" timeout="$2" cmd="$3" waited=0
  echo "Waiting for: $desc (timeout ${timeout}s)..."
  while ! dexec "$SRC_ENV && $cmd" >/dev/null 2>&1; do
    sleep 3; waited=$((waited + 3))
    if (( waited >= timeout )); then
      fail "$desc did not happen within ${timeout}s"
    fi
  done
  echo "  -> ok (${waited}s)"
}

echo "=== 1. Container + X11 access (always a full restart) ==="
xhost +local:root >/dev/null 2>&1 || echo "  (xhost not available/needed on this host — continuing)"
docker restart "$CONTAINER" >/dev/null || fail "docker restart $CONTAINER"
sleep 4

echo "=== 2. Gazebo + Nav2 + AMCL (six_corner_maze_map) ==="
dexecd "$SRC_ENV && export DISPLAY=:0 && ros2 launch tiago_128_gazebo tiago_gazebo.launch.py is_public_sim:=True navigation:=True world_name:=six_corner_maze_map > ${WS_HOST}/six_corner_gazebo.log 2>&1"
wait_for "Nav2/AMCL nodes up" 120 "ros2 node list 2>/dev/null | grep -q '^/amcl$'"
wait_for "bt_navigator up"     30 "ros2 node list 2>/dev/null | grep -q '^/bt_navigator$'"
sleep 5

echo "=== 3. AMCL tuning override (laser_likelihood_max_dist=${AMCL_LIKELIHOOD_MAX_DIST}) ==="
dexec "$SRC_ENV && ros2 param set /amcl laser_likelihood_max_dist ${AMCL_LIKELIHOOD_MAX_DIST}" \
  || fail "setting AMCL override"

echo "=== 4. Initial pose (robot spawns at map origin, matching START) ==="
dexec "$SRC_ENV && ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped '{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}'" \
  || fail "publishing /initialpose"
sleep 2

echo "=== 5. Experiment coordinator (six-corner waypoints/mask, mock BCI off, no decision timeout) ==="
# decision_timeout_sec defaults to 15.0 (a real BCI paradigm's bounded
# response window) but that's needlessly tight for a human deliberately
# testing at their own pace with a keyboard -- set it effectively
# unbounded here so the window never closes on you mid-thought. This is
# scoped to this script only; run_six_corner_demo.sh's automated/mock-BCI
# sweeps keep the real 15.0s default.
DECISION_TIMEOUT_SEC=999999.0
dexecd "$SRC_ENV && export DISPLAY=:0 && ros2 launch tiago_bci_experiment experiment.launch.py \
  use_sim_time:=true start_bci_mock:=false \
  session_id:=${SESSION_ID} participant_id:=${PARTICIPANT_ID} \
  waypoints_file:=${WS_HOST}/src/config/waypoints/six_corner_waypoints.yaml \
  mask_yaml_file:=${WS_HOST}/src/config/keepout_masks/six_corner_keepout_mask.yaml \
  map_version:=six_corner_maze_map \
  decision_timeout_sec:=${DECISION_TIMEOUT_SEC} \
  > ${WS_HOST}/six_corner_experiment.log 2>&1"
wait_for "coordinator loaded in multi-decision mode" 30 "grep -q 'multi-decision mode' ${WS_HOST}/six_corner_experiment.log"

dexec "pkill -9 -f bci_decision_publisher" >/dev/null 2>&1 || true

echo ""
echo "=== Ready for keyboard input ==="
echo "Session ID: ${SESSION_ID}"
echo ""
echo "Run this in a terminal (needs a real TTY):"
echo ""
echo "  docker exec -it ${CONTAINER} bash -lc \"${SRC_ENV} && ros2 run tiago_bci_experiment bci_decision_publisher --ros-args -p mode:=interactive -p decision_topic:=/bci_decision\""
echo ""
echo "Then type 's' to start a trial, 'l'/'r' to answer each corner, 'c' to cancel, 'q' to quit."
echo "You can watch the robot's progress live in a second terminal with:"
echo "  docker exec ${CONTAINER} tail -f ${WS_HOST}/six_corner_experiment.log | grep --line-buffered -E 'Transition:|Processing decision|TRIAL_COMPLETE|ABORTED'"
echo ""
echo "When you're done, find your CSV(s) with:"
echo "  docker exec ${CONTAINER} ls -t ${WS_HOST}/install/tiago_bci_experiment/share/tiago_bci_experiment/logs/trial_log_${SESSION_ID}_*.csv"
