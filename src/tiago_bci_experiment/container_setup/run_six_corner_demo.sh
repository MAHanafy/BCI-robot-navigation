#!/usr/bin/env bash
#
# run_six_corner_demo.sh — bring up the six-corner maze stack (multi-
# decision coordinator mode) and run automated trial(s) with a mock BCI
# answering the decision windows.
#
# STATUS (2026-09-30): reliable. 15/15 independent trials clean, wrong-turn
# recovery verified at all six corners, and a 3/3 back-to-back session
# using --trials with the multi-hop HOME between trials. six_corner_maze_map
# is experiment.launch.py's default. See docs/protocols/phase_test_protocols.md's
# "Six-Corner Maze" section for the evidence. (Before 2026-09-15 this
# script was unreliable because Gazebo was silently loading an empty
# world; that is fixed.)
#
# For a session where YOU type the decisions, use run_six_corner_keyboard.sh.
#
# Usage:
#   ./run_six_corner_demo.sh [--cleanup] [--session-id ID] [--sequence "L,L,R,R,L,L"] [--trials N]
#
#   --cleanup           kill the whole sim stack when the trial finishes.
#   --session-id ID     default: SIXCORNER_DEMO
#   --sequence SEQ      mock BCI's answers, comma-separated LEFT/RIGHT,
#                        one per corner in C1..C6 order.
#                        default: "LEFT,LEFT,RIGHT,RIGHT,LEFT,LEFT" (the
#                        maze's own correct answers, per turn_directions
#                        in six_corner_waypoints.yaml -- pass a sequence
#                        with a deliberately wrong entry, FOLLOWED by the
#                        correction, to exercise the dead-end-and-correct
#                        path, e.g. wrong at C5:
#                        "LEFT,LEFT,RIGHT,RIGHT,RIGHT,LEFT,LEFT").
#   --trials N          run N consecutive trials in one session for a real
#                        reliability sweep (default: 1). Between trials,
#                        sends HOME (the coordinator's multi-hop return:
#                        corner by corner back to START, settling at each,
#                        about 4 min) and waits for "Robot is back at START"
#                        before sending the next START.
#                        AMCL is deliberately NOT re-localized between
#                        trials -- covariance carrying over across a
#                        multi-trial session is exactly what a sweep like
#                        this is meant to characterize, matching how
#                        large_maze_map's own reliability sweeps worked.
#                        All trials land in ONE CSV (same session_id).
#
set -uo pipefail

CONTAINER="tiago-128-dev"
WS_HOST="/home/user/exchange/tiago_ws"
SESSION_ID="SIXCORNER_DEMO"
PARTICIPANT_ID="DEMO_SUBJECT"
SEQUENCE="LEFT,LEFT,RIGHT,RIGHT,LEFT,LEFT"
DO_CLEANUP=false
TRIALS=1

# AMCL tuning candidate from before the 2026-09-15 world-loading-bug fix
# (see phase_test_protocols.md's correction) -- every comparison that
# suggested this value helps was measured against an empty Gazebo world,
# so it is NOT assumed necessary anymore. Default is now the Nav2/PAL
# default (2.5, same as large_maze_map uses) for a true from-scratch
# baseline; pass --amcl-likelihood-max-dist 1.0 to re-test the old value
# once real reliability data against the corrected world exists. Applied
# live via `ros2 param set` either way (NOT written into the shared
# nav_public_sim.yaml) -- that file is also used by large_maze_map, whose
# own 8/8 reliability sweep was validated at the default; changing it
# sitewide risks regressing a maze that already works.
AMCL_LIKELIHOOD_MAX_DIST=2.5

while [[ $# -gt 0 ]]; do
  case "$1" in
    --cleanup) DO_CLEANUP=true; shift ;;
    --session-id) SESSION_ID="$2"; shift 2 ;;
    --sequence) SEQUENCE="$2"; shift 2 ;;
    --trials) TRIALS="$2"; shift 2 ;;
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

echo "=== 1. Container + X11 access (always a full restart -- see below) ==="
xhost +local:root >/dev/null 2>&1 || echo "  (xhost not available/needed on this host — continuing)"
# ALWAYS restart, even if already running: this script previously only
# started the container if it was stopped, reusing an already-running one
# otherwise. That silently ran this script's own new launches ALONGSIDE
# whatever nav/gazebo/experiment processes a prior test session had left
# running -- confirmed live (2026-09-15): a leftover coordinator from an
# earlier single-trial test kept incrementing its own trial counter and
# fought over the same topics/TF with this script's fresh stack, causing
# instant spurious "status 6" aborts that had nothing to do with the
# actual maze/AMCL configuration being tested. A full restart guarantees
# every process in the container's namespace is gone before this script
# launches anything, which is what an actual reliability sweep needs.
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

echo "=== 5. Experiment coordinator (six-corner waypoints/mask, mock BCI off — started separately in step 6) ==="
dexecd "$SRC_ENV && export DISPLAY=:0 && ros2 launch tiago_bci_experiment experiment.launch.py \
  use_sim_time:=true start_bci_mock:=false \
  session_id:=${SESSION_ID} participant_id:=${PARTICIPANT_ID} \
  waypoints_file:=${WS_HOST}/src/config/waypoints/six_corner_waypoints.yaml \
  mask_yaml_file:=${WS_HOST}/src/config/keepout_masks/six_corner_keepout_mask.yaml \
  map_version:=six_corner_maze_map \
  > ${WS_HOST}/six_corner_experiment.log 2>&1"
wait_for "coordinator loaded in multi-decision mode" 30 "grep -q 'multi-decision mode' ${WS_HOST}/six_corner_experiment.log"

for (( trial_num=1; trial_num<=TRIALS; trial_num++ )); do
  echo ""
  echo "########## Trial ${trial_num} / ${TRIALS} ##########"

  echo "=== 6. Mock BCI (answer sequence: ${SEQUENCE}) ==="
  dexec "pkill -9 -f bci_decision_publisher" >/dev/null 2>&1 || true
  sleep 1
  dexecd "$SRC_ENV && ros2 run tiago_bci_experiment bci_decision_publisher --ros-args -p mode:=automated -p auto_sequence:='${SEQUENCE}' -p decision_topic:=/bci_decision > ${WS_HOST}/six_corner_bci_trial${trial_num}.log 2>&1"
  sleep 2

  # Only look at log lines appended from this point on -- the log file
  # accumulates across every trial in the sweep, and TRIAL_COMPLETE/
  # ABORTED from an earlier trial would otherwise satisfy wait_for
  # immediately on trial 2+.
  LOG_OFFSET=$(dexec "wc -l < ${WS_HOST}/six_corner_experiment.log" 2>/dev/null || echo 0)

  echo "=== 7. Run trial ${trial_num} ==="
  dexec "$SRC_ENV && ros2 topic pub --once /experiment/cmd std_msgs/msg/String \"{data: 'START'}\"" \
    || fail "sending START command"
  wait_for "trial ${trial_num} to finish (coordinator back to IDLE/ABORTED)" 420 \
    "tail -n +$((LOG_OFFSET + 1)) ${WS_HOST}/six_corner_experiment.log | grep -qE 'TRIAL_COMPLETE|ABORTED'"

  if (( trial_num < TRIALS )); then
    # Between-trial reset now goes through the coordinator's own HOME
    # command (2026-09-21 rewrite). HOME used to be ONE long-distance
    # NavigateToPose spanning the whole maze, which was confirmed live to
    # SILENTLY STALL (robot physically stopped -- near-zero odometry
    # delta, AMCL stopped publishing entirely -- while controller_server
    # kept logging "Passing new path to controller" as if still working,
    # with Nav2 never raising an error; needed a manual CANCEL after 5+
    # minutes). This script previously worked around that by driving its
    # own raw multi-hop waypoint walk, bypassing the coordinator -- but
    # that walk had no settling between legs and left the robot in
    # marginal poses, which is its own documented failure mode.
    #
    # return_to_start() now does the multi-hop itself, properly: short
    # corner-to-corner hops in reverse through corner_sequence, each with
    # a real settle pause before the next dispatches, ending in IDLE.
    # Verified live end-to-end (7/7 hops clean, 226s). So this script just
    # sends HOME and waits for IDLE -- one mechanism, exercised the same
    # way a real session would. See docs/protocols/phase_test_protocols.md's
    # "Inter-trial reset reliability" section.
    echo "=== Returning to START via coordinator HOME (multi-hop w/ settling) ==="
    RESET_OFFSET=$(dexec "wc -l < ${WS_HOST}/six_corner_experiment.log" 2>/dev/null || echo 0)
    dexec "$SRC_ENV && ros2 topic pub --once /experiment/cmd std_msgs/msg/String \"{data: 'HOME'}\"" \
      || fail "sending HOME command"
    # Generous timeout: the full 7-hop reset measured ~226s end to end,
    # and an individual hop can legitimately take ~35s.
    wait_for "reset to START (coordinator back to IDLE)" 420 \
      "tail -n +$((RESET_OFFSET + 1)) ${WS_HOST}/six_corner_experiment.log | grep -q 'Robot is back at START'"
  fi
done

echo "=== 8. Result (all ${TRIALS} trial(s), one CSV) ==="
LATEST_CSV=$(dexec "ls -t ${WS_HOST}/trial_logs/trial_log_${SESSION_ID}_*.csv ${WS_HOST}/install/tiago_bci_experiment/share/tiago_bci_experiment/logs/trial_log_${SESSION_ID}_*.csv 2>/dev/null | head -1")
if [[ -z "$LATEST_CSV" ]]; then
  fail "no trial CSV found for session ${SESSION_ID}"
fi
echo "CSV: $LATEST_CSV"
dexec "cat '$LATEST_CSV'"

if $DO_CLEANUP; then
  echo "=== 9. Cleanup (--cleanup passed) ==="
  dexec "pkill -9 -f gzserver; pkill -9 -f 'ros2 launch'; pkill -9 -f experiment_coordinator; pkill -9 -f bci_decision_publisher; pkill -9 -f filter_mask_server; pkill -9 -f costmap_filter_info_server" || true
  echo "  -> stack torn down"
else
  echo "Stack left running."
fi

echo "=== Done ==="
