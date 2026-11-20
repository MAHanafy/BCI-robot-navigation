#!/usr/bin/env bash
#
# rehearsal.sh -- full lab stack against Gazebo standing in for the robot
# (Gazebo + its own Nav2 on ROS domain 1 = "the robot"; our stack on domain 77
# with lab_bridge between them, exactly as on hardware). No real robot needed.
# Run on the HOST.
#
#   hardware_checks/rehearsal.sh up     # ~3 min; then run trials with:
#   hardware_checks/rehearsal.sh trial RIGHT,LEFT,...   |   rehearsal.sh home
#   hardware_checks/rehearsal.sh down   # tears EVERYTHING down (orphans pile up otherwise)
set -uo pipefail
C=tiago-128-dev
W=/home/user/exchange/tiago_ws
HW=$W/src/tiago_bci_experiment/container_setup/hardware
MAP=/opt/pal/alum/share/pal_maps/maps/six_corner_maze_map/map.yaml
WPS=$W/src/config/waypoints/six_corner_waypoints.yaml
BASE="source /opt/pal/alum/setup.bash && source $W/install/setup.bash"
LAB77="$BASE && export ROS_DOMAIN_ID=77 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=/opt/pal/alum/share/cyclone_dev_cfg/config/cyclone_config.xml"
dx() { docker exec "$C" bash -c "$1"; }

case "${1:-}" in
up)
  xhost +local:root >/dev/null 2>&1
  [[ "$(docker inspect -f '{{.State.Running}}' $C)" == true ]] || { docker start $C >/dev/null; sleep 3; }
  "$0" down >/dev/null 2>&1
  docker exec -d $C bash -c "$BASE && export DISPLAY=:0 ROS_DOMAIN_ID=1 && ros2 launch tiago_128_gazebo tiago_gazebo.launch.py \
      is_public_sim:=True navigation:=True world_name:=six_corner_maze_map > $W/sim_gazebo.log 2>&1"
  echo "Gazebo starting (domain 1)..."
  for i in $(seq 1 40); do sleep 3; dx "grep -q 'Managed nodes are active' $W/sim_gazebo.log" && break; done
  dx "pkill -STOP -f '[g]zclient'; pkill -STOP -f '[r]viz2'"   # software rendering starves the planner
  docker exec -d $C bash -c "$LAB77 && export DISPLAY=:0 && ros2 launch $W/src/launch/hardware_nav.launch.py \
      map:=$MAP rehearsal:=true waypoints_file:=$WPS > $W/sim_hwnav.log 2>&1"
  for i in $(seq 1 40); do sleep 3; dx "grep -q 'lifecycle_manager_navigation.*Managed nodes are active' $W/sim_hwnav.log" && break; done
  dx "pkill -STOP -f '[r]viz2'"
  docker exec -d $C bash -c "$LAB77 && ros2 launch tiago_bci_experiment experiment.launch.py nav_namespace:=lab \
      decision_timeout_sec:=999999.0 session_id:=SIM_\$(date +%H%M) participant_id:=REHEARSAL > $W/sim_experiment.log 2>&1"
  for i in $(seq 1 20); do sleep 3; dx "grep -q 'Keepout mask received' $W/sim_experiment.log" && break; done
  docker exec -d $C bash -c "$LAB77 && python3 -u $HW/localization_guard.py > $W/sim_guard.log 2>&1"
  sleep 5
  dx "grep -q 'Managed nodes are active' $W/sim_gazebo.log && echo '  ok: Gazebo robot + its navigation'"
  dx "grep -q 'lifecycle_manager_navigation.*Managed nodes are active' $W/sim_hwnav.log && echo '  ok: lab navigation'"
  dx "grep -q 'Keepout mask received' $W/sim_experiment.log && echo '  ok: coordinator + mask'"
  dx "grep -q 'guard up' $W/sim_guard.log && echo '  ok: guard'"
  ;;
trial|home)
  arg=$([[ $1 == home ]] && echo HOME || echo "${2:?decisions, e.g. RIGHT,RIGHT,...}")
  dx "$LAB77 && cd $W/hardware_checks && python3 -u g5_trial.py $arg --timeout 600 2>&1 | grep -E 'END'"
  ;;
down)
  dx "for p in '[g]5_trial' '[l]ocalization_guard' '[e]xperiment.launch' '[h]ardware_nav.launch' '[t]iago_gazebo.launch'; do pkill -INT -f \"\$p\"; done; \
      pkill -CONT -f '[g]zclient'; pkill -CONT -f '[r]viz2'; sleep 6; \
      for p in gzserver gzclient rviz2 component_container lab_bridge controller_server planner_server bt_navigator behavior_server \
               amcl map_server lifecycle_manager velocity_smoother smoother_server waypoint_follower experiment_coordinator \
               costmap_filter_info_server joystick_relay move_group robot_state_publisher twist_mux; do pkill -9 -f \"[\${p:0:1}]\${p:1}\"; done; true"
  echo "rehearsal stopped"
  ;;
*) echo "usage: $0 up | trial DECISIONS | home | down"; exit 1 ;;
esac
