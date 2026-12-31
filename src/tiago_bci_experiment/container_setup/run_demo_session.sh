#!/usr/bin/env bash
#
# run_demo_session.sh — bring up the full sim stack on large_maze_map,
# seed keepout coverage, run one automated-mock-BCI trial end to end, and
# print the resulting CSV row. Run from the HOST (not inside the
# container) — it drives everything via `docker exec`.
#
# See docs/protocols/how_to_run_a_demo_session.md for the manual step-by-step
# this automates, and for the gotchas (X11 access, mask-file defaults,
# why the coverage sweep runs before the first trial) this script exists
# to avoid re-discovering by hand every time.
#
# Usage:
#   ./run_demo_session.sh [--cleanup] [--session-id ID] [--participant-id ID]
#
#   --cleanup          kill the whole sim stack when the demo trial
#                       finishes, instead of leaving it running.
#   --session-id ID     default: SESSION_DEMO
#   --participant-id ID default: DEMO_SUBJECT
#
set -uo pipefail

CONTAINER="tiago-128-dev"
WS_HOST="/home/user/exchange/tiago_ws"   # path as seen INSIDE the container
LOG_DIR="${WS_HOST}"
SESSION_ID="SESSION_DEMO"
PARTICIPANT_ID="DEMO_SUBJECT"
DO_CLEANUP=false

while [[ $# -gt 0 ]]; do
  case "$1" in
    --cleanup) DO_CLEANUP=true; shift ;;
    --session-id) SESSION_ID="$2"; shift 2 ;;
    --participant-id) PARTICIPANT_ID="$2"; shift 2 ;;
    *) echo "Unknown argument: $1" >&2; exit 1 ;;
  esac
done

dexec()  { docker exec "$CONTAINER" bash -lc "$1"; }
dexecd() { docker exec -d "$CONTAINER" bash -lc "$1"; }
SRC_ENV='source /opt/pal/alum/setup.bash && source '"${WS_HOST}"'/install/setup.bash'

fail() { echo "FAILED: $1" >&2; exit 1; }

# Poll a command until it succeeds (exit 0) or the timeout elapses.
# Usage: wait_for "<description>" <timeout_sec> "<docker-exec-command>"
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
# ALWAYS restart, even if already running -- reusing an already-running
# container silently ran this script's launches ALONGSIDE whatever a
# prior test session left running, causing fights over topics/TF and
# spurious failures unrelated to whatever is actually being tested.
# Confirmed live during the six-corner maze's reliability sweep
# (2026-09-15); applying the same fix here since this script has the
# identical pattern. See run_six_corner_demo.sh for the full story.
docker restart "$CONTAINER" >/dev/null || fail "docker restart $CONTAINER"
sleep 4
docker ps --format '{{.Names}}\t{{.Status}}' | grep "^${CONTAINER}" || fail "container not running after restart"

echo "=== 2. Gazebo + Nav2 + AMCL (large_maze_map) ==="
dexecd "$SRC_ENV && export DISPLAY=:0 && ros2 launch tiago_128_gazebo tiago_gazebo.launch.py is_public_sim:=True navigation:=True world_name:=large_maze_map > ${LOG_DIR}/gazebo_demo.log 2>&1"
wait_for "Nav2/AMCL nodes up" 90 "ros2 node list 2>/dev/null | grep -q '^/amcl$'"
wait_for "bt_navigator up"    30 "ros2 node list 2>/dev/null | grep -q '^/bt_navigator$'"
sleep 5   # let lifecycle managers finish activating before publishing initialpose

echo "=== 3. Initial pose (robot spawns at map origin) ==="
dexec "$SRC_ENV && ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped '{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}, covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.068]}}'" \
  || fail "publishing /initialpose"
sleep 2

echo "=== 4. Experiment coordinator + keepout servers + mock BCI (automated) ==="
dexecd "$SRC_ENV && export DISPLAY=:0 && ros2 launch tiago_bci_experiment experiment.launch.py use_sim_time:=true start_bci_mock:=true bci_mode:=automated session_id:=${SESSION_ID} participant_id:=${PARTICIPANT_ID} > ${LOG_DIR}/experiment_demo.log 2>&1"
wait_for "experiment coordinator initialized" 30 "grep -q 'Experiment Coordinator Initialized' ${LOG_DIR}/experiment_demo.log"

echo "=== 5. Coverage sweep (seed keepout coverage before the first real trial) ==="
dexec "$SRC_ENV && python3 ${WS_HOST}/src/tiago_bci_experiment/container_setup/diagnostics/coverage_sweep.py > ${LOG_DIR}/coverage_sweep_demo.log 2>&1"
grep -q "sweep complete" <(dexec "cat ${LOG_DIR}/coverage_sweep_demo.log") \
  || fail "coverage sweep did not report completion — check ${LOG_DIR}/coverage_sweep_demo.log"
echo "  -> sweep complete"

echo "=== 6. Run one trial ==="
dexec "$SRC_ENV && ros2 topic pub --once /experiment/cmd std_msgs/msg/String \"{data: 'START'}\"" \
  || fail "sending START command"
wait_for "trial to finish (coordinator back to IDLE)" 180 \
  "grep -qE 'TRIAL_COMPLETE|ABORTED' ${LOG_DIR}/experiment_demo.log"

echo "=== 7. Result ==="
LATEST_CSV=$(dexec "ls -t ${WS_HOST}/trial_logs/trial_log_${SESSION_ID}_*.csv ${WS_HOST}/install/tiago_bci_experiment/share/tiago_bci_experiment/logs/trial_log_${SESSION_ID}_*.csv 2>/dev/null | head -1")
if [[ -z "$LATEST_CSV" ]]; then
  fail "no trial CSV found for session ${SESSION_ID}"
fi
echo "CSV: $LATEST_CSV"
dexec "cat '$LATEST_CSV'"

if $DO_CLEANUP; then
  echo "=== 8. Cleanup (--cleanup passed) ==="
  dexec "pkill -9 -f gzserver; pkill -9 -f 'ros2 launch'; pkill -9 -f experiment_coordinator; pkill -9 -f bci_decision_publisher; pkill -9 -f filter_mask_server; pkill -9 -f costmap_filter_info_server" || true
  echo "  -> stack torn down"
else
  echo "Stack left running — rerun with --cleanup to tear it down automatically, or kill it by hand (see docs/protocols/how_to_run_a_demo_session.md step 9)."
fi

echo "=== Done ==="
