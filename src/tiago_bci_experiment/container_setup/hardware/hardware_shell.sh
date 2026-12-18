#!/usr/bin/env bash
#
# hardware_shell.sh -- open a shell in the tiago-128-dev container on the
# private LAB network (domain 77, /lab topics; lab_env.sh via hardware_bashrc),
# green "(TIAGO-LAB d77)" prompt. It never joins the robot's own domain; only
# lab_bridge does. Run on the HOST (e.g. in a terminator pane):
#
#     ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_shell.sh
#
# The shell comes up with PAL + workspace sourced. A red "NOT READY" prompt
# means lab_env.sh found a problem (it prints what). Open one per pane.
#
# Starts the container if it is stopped, never restarts it, so it is safe
# to open extra panes while things are running.
set -euo pipefail

CONTAINER="tiago-128-dev"
RC="/home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_bashrc"

if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
  echo "Starting ${CONTAINER}..."
  # its main program is a GUI terminal: allow it on the desktop display, also over SSH (2026-11-25)
  DISPLAY=:0 XAUTHORITY="${XAUTHORITY:-$(ls -t /run/user/$(id -u)/.mutter-Xwaylandauth.* /run/user/$(id -u)/gdm/Xauthority 2>/dev/null | head -1)}" xhost +local:root >/dev/null 2>&1
  docker start "$CONTAINER" >/dev/null
  sleep 3
  [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" == true ]] || {
    echo "${CONTAINER} stopped again: log in at this machine's screen (desktop session), then retry"; exit 1; }
fi

# Pass through only the overrides actually set on the host; hardware_env.sh
# has the defaults (and detects/caches the robot's domain ID).
ENV_ARGS=()
for v in TIAGO_DOMAIN_ID TIAGO_ROBOT_IP TIAGO_WIFI_IFACE; do
  [[ -n "${!v:-}" ]] && ENV_ARGS+=(-e "$v=${!v}")
done

exec docker exec -it "${ENV_ARGS[@]}" "$CONTAINER" bash --rcfile "$RC" -i
