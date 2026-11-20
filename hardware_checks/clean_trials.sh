#!/usr/bin/env bash
#
# clean_trials.sh -- the "N clean trials in a row" check before participant
# sessions (agreed 2026-11-19). Run on the HOST with the robot on START and an
# experiment session running (hardware_session.sh experiment). Each round is a
# scripted trial (mix of all-correct and planned wrong turns, so the back-out is
# exercised) followed by the autonomous return. Stops at the first failure.
#
#   hardware_checks/clean_trials.sh [N=5]
#
# A round is CLEAN only if: the trial completes, the return reaches START, the
# guard sent no CANCEL, no departure was held into an abort, Nav2 ran no
# recovery (wait / backup / "Collision Ahead" / exceeded time), and the operator
# saw no drift toward the tape (asked after each round).
set -uo pipefail
N="${1:-5}"
C=tiago-128-dev
W=/home/user/exchange/tiago_ws
H=$HOME/exchange/tiago_ws
LAB="source /opt/pal/alum/setup.bash && source $W/install/setup.bash && source $W/src/tiago_bci_experiment/container_setup/hardware/lab_env.sh >/dev/null"
PLANS=("RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT"
       "RIGHT,RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT"            # wrong at C3, corrected
       "RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT"
       "LEFT,RIGHT,RIGHT,LEFT,LEFT,RIGHT,LEFT,RIGHT"        # wrong at C1 and C6
       "RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT")
count() { grep -cE "$2" "$1" 2>/dev/null || echo 0; }
RECOV='Running (wait|backup)|Collision Ahead|Exceeded time'
pass=0
printf '%-6s %-9s %-10s %-6s %-6s %-6s %-9s %s\n' round trial return guard held recov min_align verdict
for i in $(seq 1 "$N"); do
  plan="${PLANS[$(( (i - 1) % ${#PLANS[@]} ))]}"
  g0=$(count $H/hw_guard.log 'LOCALIZATION GUARD'); h0=$(count $H/hw_experiment.log 'Holding goal')
  a0=$(count $H/hw_experiment.log 'not trusted'); r0=$(grep behavior_server $H/hw_nav.log | grep -cE "$RECOV")
  l0=$(wc -l < $H/hw_guard.log)
  out=$(docker exec "$C" bash -lc "$LAB && cd $W/hardware_checks && python3 -u g5_trial.py $plan --timeout 480 2>&1 | grep END; \
        python3 -u g5_trial.py HOME --timeout 480 2>&1 | grep END")
  t=$(echo "$out" | sed -n 1p | grep -oE 'TRIAL_COMPLETE|ABORTED|TRIAL_FAILED|TIMEOUT|OUT_OF_DECISIONS' || echo '?')
  r=$(echo "$out" | sed -n 2p | grep -oE 'HOME_REACHED|ABORTED|TIMEOUT' || echo '?')
  g=$(( $(count $H/hw_guard.log 'LOCALIZATION GUARD') - g0 )); hd=$(( $(count $H/hw_experiment.log 'Holding goal') - h0 ))
  ab=$(( $(count $H/hw_experiment.log 'not trusted') - a0 )); rc=$(( $(grep behavior_server $H/hw_nav.log | grep -cE "$RECOV") - r0 ))
  ma=$(tail -n +"$((l0 + 1))" $H/hw_guard.log | grep -E ' align ' | grep -E 'NAVIGATING|RETURNING|RECENTERING' \
       | sed -E 's/.* align +([0-9]+)\.\..*/\1/' | sort -n | head -1)
  ok=1; [[ $t == TRIAL_COMPLETE && $r == HOME_REACHED && $g == 0 && $ab == 0 && $rc == 0 ]] || ok=0
  verdict=$([[ $ok == 1 ]] && echo clean || echo FAIL)
  printf '%-6s %-9s %-10s %-6s %-6s %-6s %-9s %s\n' "$i/$N" "${t:0:9}" "$r" "$g" "$hd" "$rc" "${ma:-?}%" "$verdict"
  if [[ $ok == 1 ]]; then
    read -r -p "  Did you see any drift toward the tape in round $i? [n/y] " drift
    [[ "${drift,,}" == y* ]] && { echo "  -> FAIL (operator saw drift)"; ok=0; }
  fi
  [[ $ok == 1 ]] || { echo "STOPPED at round $i: $pass clean in a row. Robot is stopped; check before any participant."; exit 1; }
  pass=$((pass + 1))
done
echo "PASS: $pass clean trials in a row (held departures that recovered are allowed; see column 'held')."
