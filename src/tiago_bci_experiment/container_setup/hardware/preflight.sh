#!/usr/bin/env bash
#
# preflight.sh -- run the READ-ONLY robot check from a lab shell. It
# joins the robot's network for this one command only (hardware_env.sh in a
# subshell), so the lab shell itself stays on the private lab network.
#
#     bash /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/preflight.sh
#
# Extra arguments are passed to robot_preflight_check.py (e.g. --listen 10).
HW=/home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware
(
  export CYCLONEDDS_URI=/opt/pal/alum/share/cyclone_dev_cfg/config/cyclone_config.xml
  unset PAL_ROBOT_CONNECTED TIAGO_HARDWARE_ENV
  source "$HW/hardware_env.sh" || exit 1
  python3 "$HW/robot_preflight_check.py" "$@"
)
