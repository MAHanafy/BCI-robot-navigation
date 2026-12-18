#!/usr/bin/env bash
#
# refresh_map.sh -- daily map refresh in the SAME map frame (2026-11-19).
# Run on the HOST. The area outside the rope changes from day to day (desks,
# people); with too much unmapped clutter the scan-matching localizer slipped
# and the robot drifted across the tape (19 Nov, pilot). This continues the
# existing pose graph so today's furniture is added while the map frame -- and
# with it the keepout mask, waypoints and tape positions -- stays the same.
#
#   refresh_map.sh start [BASE]      robot parked on START; BASE default hardware_room_v2
#     ... drive slowly by keyboard: every corridor both ways, pause at START and
#         at each corner, look around the START area last; 5-10 min ...
#   refresh_map.sh save NAME [BASE]  e.g. NAME=hardware_room_v2_1119
#   HW_MAZE_NAME=NAME .../hardware_session.sh experiment
set -euo pipefail
CMD="${1:?usage: refresh_map.sh start [BASE] | save NAME [BASE]}"
C=tiago-128-dev
W=/home/user/exchange/tiago_ws
HW=$W/src/tiago_bci_experiment/container_setup/hardware
M=$W/src/config/maps
LAB="source /opt/pal/alum/setup.bash && source $W/install/setup.bash && source $HW/lab_env.sh >/dev/null"
dx() { docker exec "$C" bash -lc "$1"; }

if [[ "$CMD" == start ]]; then
  BASE="${2:-hardware_room_v2}"
  # start the container if this machine was restarted (2026-11-25)
  [[ "$(docker inspect -f '{{.State.Running}}' $C 2>/dev/null)" == true ]] || { DISPLAY=:0 XAUTHORITY="${XAUTHORITY:-$(ls -t /run/user/$(id -u)/.mutter-Xwaylandauth.* /run/user/$(id -u)/gdm/Xauthority 2>/dev/null | head -1)}" xhost +local:root >/dev/null 2>&1; docker start $C >/dev/null; sleep 3; }
  "$(dirname "$(readlink -f "$0")")/hardware_session.sh" stop
  docker exec -d "$C" bash -lc "$LAB && export DISPLAY=:0 && ros2 launch $W/src/launch/hardware_nav.launch.py mode:=slam \
    continue_map:=$M/$BASE waypoints_file:=$W/src/config/waypoints/${BASE}_waypoints.yaml > $W/hw_refresh.log 2>&1"
  for i in $(seq 1 30); do
    sleep 3
    dx "grep -qiE 'deserializ|Registering sensor|Loaded' $W/hw_refresh.log" && break
    dx "grep -qE 'RuntimeError|exception' $W/hw_refresh.log" && { dx "grep -E 'RuntimeError|exception' $W/hw_refresh.log"; exit 1; }
  done
  echo "Mapping continues from $BASE, robot assumed on START. Log: tiago_ws/hw_refresh.log"
  echo "Drive slowly in a lab shell (hardware_shell.sh):"
  echo "  ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/lab/cmd_vel -p speed:=0.15 -p turn:=0.4"
  echo "Then: $0 save ${BASE}_$(date +%m%d) $BASE"
  exit 0
fi

if [[ "$CMD" == save ]]; then
  NAME="${2:?usage: refresh_map.sh save NAME [BASE]}"; BASE="${3:-hardware_room_v2}"
  [[ "$NAME" =~ ^[A-Za-z0-9_]+$ ]] || { echo "NAME: letters, digits, _ only"; exit 1; }
  dx "test ! -e $M/$NAME.yaml" || { echo "$NAME exists already; pick another name"; exit 1; }
  dx "$LAB && bash $HW/save_lab_map.sh $NAME"
  dx "$LAB && ros2 service call /lab/slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \"{filename: '$M/$NAME'}\"" | tail -2
  dx "test -s $M/$NAME.posegraph" || { echo "pose graph not saved"; exit 1; }
  # same frame -> same corridor and waypoints, under the new name
  dx "cd $W/src/config && cp waypoints/${BASE}_waypoints.yaml waypoints/${NAME}_waypoints.yaml && \
      cp keepout_masks/${BASE}_keepout_mask.png keepout_masks/${NAME}_keepout_mask.png && \
      sed 's/${BASE}_keepout_mask.png/${NAME}_keepout_mask.png/' keepout_masks/${BASE}_keepout_mask.yaml > keepout_masks/${NAME}_keepout_mask.yaml && \
      chown --reference=$W waypoints/${NAME}_waypoints.yaml keepout_masks/${NAME}_keepout_mask.* $M/$NAME.* 2>/dev/null || true"
  echo "Saved $NAME (map, pose graph; corridor + waypoints copied from $BASE)."
  echo "Next: stop mapping: $(dirname "$(readlink -f "$0")")/hardware_session.sh stop"
  echo "      HW_MAZE_NAME=$NAME PARTICIPANT=PILOT .../hardware_session.sh experiment"
  exit 0
fi
echo "usage: $0 start [BASE] | save NAME [BASE]"; exit 1
