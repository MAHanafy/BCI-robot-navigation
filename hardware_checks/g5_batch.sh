#!/usr/bin/env bash
# g5_batch.sh -- G5 trials 2..10 on the real robot: HOME, then a trial, x9.
# START_AT=N resumes at trial N (2..10). SKIP_FIRST_HOME=1 when the robot is already parked on START.
# Halts on: trial not TRIAL_COMPLETE, HOME not reached, any Nav2 recovery /
# costmap clear, a localization warning or < 0.30 m boundary clearance in the
# coordinator CSV, or bad localization at START. Run on the HOST.
W=/home/user/exchange/tiago_ws; H=$HOME/exchange/tiago_ws
LAB="source /opt/pal/alum/setup.bash && source $W/install/setup.bash && source $W/src/tiago_bci_experiment/container_setup/hardware/lab_env.sh >/dev/null"
CSV=$(ls -t $H/trial_logs/trial_log_HW_*_G5*.csv $H/install/tiago_bci_experiment/share/tiago_bci_experiment/logs/trial_log_HW_*_G5*.csv 2>/dev/null | head -1)
recov() { grep -cE "clear entirely|lab.behavior_server\]: (Running|Attempting)|Timed out while waiting" $H/hw_nav.log; }
# correct: C1 R, C2 R, C3 L, C4 L, C5 R, C6 R ; listed = corners answered wrong first
PLANS=("none" "C2" "C4" "C5" "C6" "C1 C6" "none" "C2 C5" "C3 C4")
declare -A OK=([C1]=RIGHT [C2]=RIGHT [C3]=LEFT [C4]=LEFT [C5]=RIGHT [C6]=RIGHT)
flip() { [ "$1" = LEFT ] && echo RIGHT || echo LEFT; }
n=${START_AT:-2}
for plan in "${PLANS[@]:$((n-2))}"; do
  seq=""
  for c in C1 C2 C3 C4 C5 C6; do
    [[ " $plan " == *" $c "* ]] && seq+="$(flip ${OK[$c]}),"
    seq+="${OK[$c]},"
  done
  seq=${seq%,}
  echo "################ TRIAL $n (wrong at: $plan) $(date +%H:%M:%S) ################"
  r0=$(recov)
  if [ "$n" -eq "${START_AT:-2}" ] && [ "${SKIP_FIRST_HOME:-0}" = 1 ]; then
    echo "--- (robot already parked on START; skipping HOME)"
  else
  echo "--- HOME"
  out=$(docker exec tiago-128-dev bash -lc "$LAB && python3 -u $W/hardware_checks/g5_trial.py HOME --timeout 420" 2>&1); echo "$out" | tail -2
  echo "$out" | grep -q "END: HOME_REACHED" || { echo "HALT: HOME not reached"; exit 1; }
  fi
  chk=$(docker exec tiago-128-dev bash -lc "$LAB && python3 $W/src/tiago_bci_experiment/container_setup/hardware/localization_check.py" 2>&1 | grep -E "laser|vs START|READ"); echo "$chk"
  echo "$chk" | grep -q "localized well" || { echo "HALT: not localized at START"; exit 1; }
  rows0=$(wc -l < "$CSV")
  echo "--- trial: $seq"
  out=$(docker exec tiago-128-dev bash -lc "$LAB && python3 -u $W/hardware_checks/g5_trial.py $seq --timeout 600" 2>&1); echo "$out" | tail -1
  python3 - "$CSV" "$rows0" <<'PY'
import csv, sys
rows = list(csv.DictReader(open(sys.argv[1])))[int(sys.argv[2]) - 1:]
cl = [float(r['minimum_boundary_clearance_m']) for r in rows if r['minimum_boundary_clearance_m'] not in ('', 'inf', 'N/A')]
warn = [r for r in rows if r['localization_warning'] not in ('NO', '')]
print(f"    rows {len(rows)}, results {[r['nav_result'] for r in rows]}, min clearance {min(cl) if cl else 'n/a'}, loc warnings {len(warn)}")
sys.exit(1 if warn or (cl and min(cl) < 0.30) else 0)
PY
  [ $? -eq 0 ] || { echo "HALT: clearance or localization warning"; exit 1; }
  r1=$(recov); [ "$r1" -eq "$r0" ] || { echo "HALT: Nav2 recovery/timeout during trial or HOME ($((r1-r0)))"; exit 1; }
  echo "$out" | grep -q "END: TRIAL_COMPLETE" || { echo "HALT: trial did not complete"; exit 1; }
  n=$((n+1))
done
echo "ALL 9 TRIALS DONE $(date +%H:%M:%S)"
