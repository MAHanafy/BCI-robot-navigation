#!/usr/bin/env bash
#
# save_lab_map.sh NAME -- save the map being built by
# `hardware_nav.launch.py mode:=slam` (published on the private /lab/map)
# to THIS machine:
#
#     tiago_ws/src/config/maps/NAME.yaml + NAME.pgm
#
# Run it in a hardware shell (hardware_shell.sh) while mapping is still
# running. Nothing is written to the robot.
set -euo pipefail
NAME="${1:?usage: save_lab_map.sh NAME   (e.g. hardware_room)}"
NS="${2:-lab}"
OUT="/home/user/exchange/tiago_ws/src/config/maps/${NAME}"

if [[ -e "${OUT}.yaml" ]]; then
  echo "Refusing to overwrite ${OUT}.yaml -- pick another name or move the old one first." >&2
  exit 1
fi

ros2 run nav2_map_server map_saver_cli -t "/${NS}/map" -f "${OUT}" \
  --ros-args -p use_sim_time:=true -r /clock:="/${NS}/clock" -p save_map_timeout:=20.0
chown --reference=/home/user/exchange/tiago_ws "${OUT}".* 2>/dev/null || true
echo "Saved: ${OUT}.yaml"
echo "Next: ros2 launch /home/user/exchange/tiago_ws/src/launch/hardware_nav.launch.py map:=${OUT}.yaml"
