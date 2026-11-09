#!/usr/bin/env bash
#
# hardware_shell.sh -- open a shell in the tiago-128-dev container that
# can see the REAL robot. Run on the HOST (e.g. in a terminator pane):
#
#     ~/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_shell.sh
#
# The shell comes up with PAL + workspace sourced and hardware_env.sh
# applied (PAL's robot-connection DDS config: Wi-Fi interface, robot as
# discovery peer, robot's domain ID), with a yellow "(TIAGO-HW d<N>)"
# prompt so you can tell it apart from a sim shell. Open one of these per
# terminal pane you need.
#
# Overrides (export on the host first): TIAGO_DOMAIN_ID, TIAGO_ROBOT_IP,
# TIAGO_WIFI_IFACE -- see hardware_env.sh.
#
# Does not restart the container (unlike the sim scripts), so it is safe
# to open extra panes while things are running.
set -euo pipefail

CONTAINER="tiago-128-dev"
RC="/home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_bashrc"

if [[ "$(docker inspect -f '{{.State.Running}}' "$CONTAINER" 2>/dev/null)" != "true" ]]; then
  echo "Starting ${CONTAINER}..."
  docker start "$CONTAINER" >/dev/null
  sleep 2
fi

# Pass through only the overrides actually set on the host; hardware_env.sh
# has the defaults (and detects/caches the robot's domain ID).
ENV_ARGS=()
for v in TIAGO_DOMAIN_ID TIAGO_ROBOT_IP TIAGO_WIFI_IFACE; do
  [[ -n "${!v:-}" ]] && ENV_ARGS+=(-e "$v=${!v}")
done

exec docker exec -it "${ENV_ARGS[@]}" "$CONTAINER" bash --rcfile "$RC" -i
