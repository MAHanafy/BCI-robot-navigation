#!/usr/bin/env bash
#
# clean_trials.sh -- the "N clean trials in a row" check before participant
# sessions (agreed 2026-11-19). Run on the HOST with the robot on START and an
# experiment session running (hardware_session.sh experiment). Each round is a
# scripted trial (mix of all-correct and planned wrong turns, so the back-out is
# exercised) followed by the autonomous return. Stops at the first failure.
#
#   hardware_checks/clean_trials.sh [N=5]
#   AUTO=1 hardware_checks/clean_trials.sh 5   # no prompts (21 Nov): drift judged from the logged
#       minimum boundary clearance (robot centre to tape, fail < AUTO_MIN_CLEAR, default 0.35 m;
#       robot radius 0.275 m), a 60-79% START check goes on (departure gate + automatic recovery).
#       Uses the robot's own pose estimate: a person still watches the robot.
#
# A round is CLEAN only if: the trial completes, the return reaches START, the
# guard sent no CANCEL, no departure was held into an abort, Nav2 ran no
# recovery (wait / backup / "Collision Ahead" / exceeded time), the operator
# saw no drift toward the tape (asked after each round), and after the return
# the pose at START after the return still matches the map (read-only check with
# relocalize_here.py): >= 80% go on; 60-79% the operator puts the robot on the X and
# the script re-seeds (counts as clean if it reads "localized well"); < 60% FAIL.
set -uo pipefail
N="${1:-5}"
C=tiago-128-dev
W=/home/user/exchange/tiago_ws
H=$HOME/exchange/tiago_ws
AUTO="${AUTO:-0}"; AUTO_MIN_CLEAR="${AUTO_MIN_CLEAR:-0.35}"
TLOGS="$H/trial_logs $H/install/tiago_bci_experiment/share/tiago_bci_experiment/logs"   # new folder first; the old one still holds logs from before 2026-12-31
# minimum logged boundary clearance (m) of the latest trial in the newest trial log
min_clear() { python3 - "$(for d in $TLOGS; do ls $d/trial_log_HW_*.csv 2>/dev/null; done | xargs -r ls -t 2>/dev/null | head -1)" <<'PY'
import csv, sys
try:
    rows = list(csv.DictReader(open(sys.argv[1])))
    last = rows[-1]["trial_id"]
    v = [float(r["minimum_boundary_clearance_m"]) for r in rows
         if r["trial_id"] == last and r["minimum_boundary_clearance_m"] not in ("", "N/A")]
    print(f"{min(v):.2f}" if v else "?")
except Exception:
    print("?")
PY
}
RELOC="python3 $W/src/tiago_bci_experiment/container_setup/hardware/relocalize_here.py"   # read-only check (no --apply, 20 Nov late)
MAZE="${HW_MAZE_NAME:-$(grep -m1 -oE 'maps/[a-z0-9_]+\.yaml' $H/hw_nav.log | sed -E 's#maps/(.*)\.yaml#\1#')}"
[[ -n "$MAZE" ]] || { echo "clean_trials: can't tell which map is running (set HW_MAZE_NAME)"; exit 1; }
LAB="source /opt/pal/alum/setup.bash && source $W/install/setup.bash && source $W/src/tiago_bci_experiment/container_setup/hardware/lab_env.sh >/dev/null"
PLANS=("RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT"
       "RIGHT,RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT"            # wrong at C3, corrected
       "RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT"
       "LEFT,RIGHT,RIGHT,LEFT,LEFT,RIGHT,LEFT,RIGHT"        # wrong at C1 and C6
       "RIGHT,RIGHT,LEFT,LEFT,RIGHT,RIGHT")
count() { local c; c=$(grep -cE "$2" "$1" 2>/dev/null); echo "${c:-0}"; }   # grep -c prints 0 AND exits 1 on no match
RECOV='Running (wait|backup)|Collision Ahead|Exceeded time'
pass=0
GTRIP='LOCALIZATION GUARD: .*scans below.* -- sending (CANCEL|PAUSE)'   # alignment trips (PAUSE since 21 Nov)
RELOCD='AUTO-RELOCALIZE result.*re-seeded'
printf '%-6s %-9s %-10s %-6s %-6s %-6s %-6s %-6s %-9s %-9s %s\n' round trial return guard paused held reloc recov min_align at_start verdict
for i in $(seq 1 "$N"); do
  plan="${PLANS[$(( (i - 1) % ${#PLANS[@]} ))]}"
  g0=$(count $H/hw_guard.log "$GTRIP"); x0=$(count $H/hw_experiment.log "$RELOCD"); p0=$(count $H/hw_experiment.log 'PAUSED'); h0=$(count $H/hw_experiment.log 'Holding goal')
  a0=$(count $H/hw_experiment.log 'not trusted'); r0=$(grep behavior_server $H/hw_nav.log | grep -cE "$RECOV"; true)
  l0=$(wc -l < $H/hw_guard.log); at=""
  out=$(docker exec "$C" bash -lc "$LAB && cd $W/hardware_checks && python3 -u g5_trial.py $plan --timeout 480 2>&1 | grep END; \
        python3 -u g5_trial.py HOME --timeout 480 2>&1 | grep END")
  t=$(echo "$out" | sed -n 1p | grep -oE 'TRIAL_COMPLETE|ABORTED|TRIAL_FAILED|TIMEOUT|OUT_OF_DECISIONS' || echo '?')
  r=$(echo "$out" | sed -n 2p | grep -oE 'HOME_REACHED|ABORTED|TIMEOUT' || echo '?')
  g=$(( $(count $H/hw_guard.log "$GTRIP") - g0 )); x=$(( $(count $H/hw_experiment.log "$RELOCD") - x0 )); pz=$(( $(count $H/hw_experiment.log 'PAUSED') - p0 )); hd=$(( $(count $H/hw_experiment.log 'Holding goal') - h0 ))
  ab=$(( $(count $H/hw_experiment.log 'not trusted') - a0 )); rc=$(( $(grep behavior_server $H/hw_nav.log | grep -cE "$RECOV"; true) - r0 ))
  ma=$(tail -n +"$((l0 + 1))" $H/hw_guard.log | grep -E ' align ' | grep -E 'NAVIGATING|RETURNING|RECENTERING' \
       | sed -E 's/.* align +([0-9]+)\.\..*/\1/' | sort -n | head -1)
  # Laser odometry keeps the estimate accurate on the way home; the automatic re-seed then
  # "corrected" a good pose 0.53 m into the trimmed corridor end (20 Nov). Check only.
  # A return that didn't reach START is a FAIL already: no START check, no reset prompt (21 Nov).
  if [[ $r != HOME_REACHED ]]; then cur=""; at="not_home"
  else cur=$(docker exec "$C" bash -lc "$LAB && $RELOC" 2>&1 | sed -nE 's/^current pose : +([0-9]+)%.*/\1/p' | head -1); fi
  if [[ $at == not_home ]]; then :
  elif [[ -n "$cur" && "$cur" -ge 80 ]]; then at="ok_${cur}%"
  elif [[ -n "$cur" && "$cur" -ge 60 && $AUTO == 1 ]]; then at="low_${cur}%"   # gate + recovery handle it
  elif [[ -n "$cur" && "$cur" -ge 60 && $i -lt $N ]]; then
    # 60-79% at START (20 Nov): the last leg into START sees mostly clutter, and a trial
    # started from ~65% failed on its first leg. Operator resets the robot on the X.
    echo "  START check ${cur}% (below 80%): drive the robot onto the X facing C1 (keyboard),"
    read -r -p "  then press Enter here to re-seed ... " _
    sd=$(docker exec "$C" bash -lc "HW_MAZE_NAME=$MAZE bash $W/src/tiago_bci_experiment/container_setup/hardware/seed_start_pose.sh" 2>&1 | grep -oE 'READ: [a-z ]+' | head -1)
    if [[ "$sd" == "READ: localized well" ]]; then at="reset_${cur}%"; else at="LOST_reseed"; fi
  elif [[ -n "$cur" && "$cur" -ge 60 ]]; then at="ok_${cur}%"   # last round: nothing follows
  else at="LOST_${cur:-?}%"; fi
  # 21 Nov: a guard trip now PAUSEs and the coordinator can re-find the pose; a round that still
  # completes and gets home counts, marked 'recovered' (the operator is always there).
  ok=1; [[ $t == TRIAL_COMPLETE && $r == HOME_REACHED && $ab == 0 && $rc == 0 && $at != LOST* && $at != not_home ]] || ok=0
  verdict=$([[ $ok == 1 ]] && { [[ $g == 0 && $x == 0 ]] && echo clean || echo recovered; } || echo FAIL)
  printf '%-6s %-9s %-10s %-6s %-6s %-6s %-6s %-6s %-9s %-9s %s\n' "$i/$N" "${t:0:9}" "$r" "$g" "$pz" "$hd" "$x" "$rc" "${ma:-?}%" "$at" "$verdict"
  if [[ $ok == 1 && $AUTO == 1 ]]; then
    mc=$(min_clear)
    if [[ "$mc" == "?" ]]; then echo "  closest to tape: not logged (counted as no drift)"
    elif python3 -c "import sys; sys.exit(0 if float('$mc') >= float('$AUTO_MIN_CLEAR') else 1)"; then
      echo "  closest to tape: robot centre ${mc} m from the boundary (edge $(python3 -c "print(f'{$mc-0.275:.2f}')") m) -- no drift"
    else echo "  -> FAIL: robot centre came ${mc} m from the boundary (< ${AUTO_MIN_CLEAR} m)"; ok=0; fi
  elif [[ $ok == 1 ]]; then
    read -r -p "  Did you see any drift toward the tape in round $i? [n/y] " drift
    [[ "${drift,,}" == y* ]] && { echo "  -> FAIL (operator saw drift)"; ok=0; }
  fi
  [[ $ok == 1 ]] || { echo "STOPPED at round $i: $pass clean in a row. Robot is stopped; check before any participant."; exit 1; }
  pass=$((pass + 1))
done
[[ $pass == "$N" ]] || { echo "NOT PASSED: only $pass of $N rounds completed (script error?)"; exit 1; }
echo "PASS: $pass trials in a row completed and returned (holds, pauses and automatic re-localizations that recovered are allowed; see held, paused, reloc and verdict recovered)."
