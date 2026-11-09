#!/usr/bin/env bash
# Static planner check on domain 89 (loopback). Robot not needed.
set -o pipefail
source /opt/pal/alum/setup.bash; export ROS_DOMAIN_ID=89
W=/home/user/exchange/tiago_ws; C=$W/src/config; D=$W/hardware_checks/plancheck; L=/opt/ros/humble/lib
N=${HW_MAZE_NAME:-hardware_room}; export HW_MAZE_NAME=$N
read SX SY SYAW < <(python3 -c "import yaml;s=yaml.safe_load(open('$C/waypoints/${N}_waypoints.yaml'))['waypoints']['START'];print(s['x'],s['y'],s['yaw'])")
python3 - <<PY
import yaml
src = yaml.safe_load(open('$W/src/tiago_bci_experiment/container_setup/patches/pmb2_2dnav_nav_public_sim.yaml'))
out = {'planner_server': src['planner_server'], 'global_costmap': src['global_costmap']}
gc = out['global_costmap']['global_costmap']['ros__parameters']
for s in (out['planner_server']['ros__parameters'], gc): s['use_sim_time'] = False
gc['plugins'] = [p for p in gc['plugins'] if p != 'obstacle_layer']   # no live laser in a static check
yaml.safe_dump(out, open('/tmp/plancheck_params.yaml', 'w'))
PY
pids=()
$L/tf2_ros/static_transform_publisher --frame-id map --child-frame-id odom >/dev/null 2>&1 & pids+=($!)
$L/tf2_ros/static_transform_publisher --x $SX --y $SY --yaw $SYAW --frame-id odom --child-frame-id base_footprint >/dev/null 2>&1 & pids+=($!)
$L/tf2_ros/static_transform_publisher --frame-id base_footprint --child-frame-id base_link >/dev/null 2>&1 & pids+=($!)
$L/nav2_map_server/map_server --ros-args -p yaml_filename:=$C/maps/${N}.yaml >/dev/null 2>&1 & pids+=($!)
$L/nav2_map_server/costmap_filter_info_server --ros-args --params-file $C/keepout_masks/keepout_filter_info.yaml -p use_sim_time:=false >/dev/null 2>&1 & pids+=($!)
$L/nav2_map_server/map_server --ros-args -r __node:=filter_mask_server -p yaml_filename:=$C/keepout_masks/${N}_keepout_mask.yaml -p topic_name:=/keepout_filter_mask -r map:=/keepout_filter_mask >/dev/null 2>&1 & pids+=($!)
$L/nav2_planner/planner_server --ros-args --params-file /tmp/plancheck_params.yaml > /tmp/plancheck_planner.log 2>&1 & pids+=($!)
$L/nav2_lifecycle_manager/lifecycle_manager --ros-args -p autostart:=true -p "node_names:=[map_server, costmap_filter_info_server, filter_mask_server, planner_server]" >/dev/null 2>&1 & pids+=($!)
sleep 8
python3 $D/plan_check.py 2>&1 | tee $D/plan_check_result_${N}.txt
kill "${pids[@]}" 2>/dev/null; sleep 1; kill -9 "${pids[@]}" 2>/dev/null; wait 2>/dev/null
grep -E "Received filter mask|KeepoutFilter" /tmp/plancheck_planner.log | head -3
