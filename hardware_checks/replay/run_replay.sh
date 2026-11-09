#!/usr/bin/env bash
# Replay the 2026-11-07 turn-test bag through a fresh AMCL (PAL real-robot
# profile) on a private test domain, with a given laser time offset, and
# score laser-on-map match once per second. Usage: run_replay.sh OFFSET_S OUT.csv
set -o pipefail
OFF="$1"; OUT="$2"
W=/home/user/exchange/tiago_ws; R=$W/hardware_checks/replay
BAG=$W/hardware_checks/bags/$(ls $W/hardware_checks/bags | head -1)
source /opt/pal/alum/setup.bash
export ROS_DOMAIN_ID=88   # private test domain, loopback only (PAL dev config)
python3 - <<PY
import yaml
p = yaml.safe_load(open('$W/src/tiago_bci_experiment/container_setup/patches/pmb2_2dnav_nav_public_sim.yaml'))['amcl']['ros__parameters']
p.update({'alpha1': 0.05, 'alpha2': 0.2, 'alpha3': 0.2, 'alpha4': 0.05, 'max_particles': 5000, 'min_particles': 500,
          'update_min_a': 0.2, 'update_min_d': 0.1, 'laser_likelihood_max_dist': 2.0,
          'recovery_alpha_fast': 0.0, 'recovery_alpha_slow': 0.0,
          'scan_topic': '/r/scan', 'use_sim_time': True, 'set_initial_pose': True,
          'initial_pose': {'x': -1.0, 'y': 13.12, 'z': 0.0, 'yaw': -1.62}})
yaml.safe_dump({'amcl': {'ros__parameters': p}}, open('/tmp/replay_amcl.yaml', 'w'))
PY
RM="-r /clock:=/lab/clock -r /tf:=/r/tf -r /tf_static:=/r/tf_static -r map:=/r/map"
python3 $R/replay_relay.py "$OFF" & P1=$!
python3 $R/replay_score.py "$OUT" & P2=$!
/opt/ros/humble/lib/nav2_map_server/map_server --ros-args $RM -p use_sim_time:=true -p yaml_filename:=$W/src/config/maps/hardware_room.yaml -p topic_name:=/r/map >/dev/null 2>&1 & P3=$!
/opt/ros/humble/lib/nav2_amcl/amcl --ros-args $RM --params-file /tmp/replay_amcl.yaml >/tmp/replay_amcl_$$.log 2>&1 & P4=$!
/opt/ros/humble/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r /clock:=/lab/clock -p use_sim_time:=true -p autostart:=true -p "node_names:=[map_server, amcl]" >/dev/null 2>&1 & P5=$!
sleep 6
( sleep 8; for i in $(seq 1 120); do ros2 service call /request_nomotion_update std_srvs/srv/Empty >/dev/null 2>&1; sleep 0.4; done ) & P6=$!
ros2 bag play "$BAG" --topics /scan_raw /mobile_base_controller/odom /lab/tf /lab/tf_static /lab/clock \
  --remap /lab/tf:=/bag/tf /lab/tf_static:=/bag/tf_static /scan_raw:=/bag/scan >/dev/null 2>&1
sleep 3
kill $P1 $P2 $P3 $P4 $P5 $P6 2>/dev/null; sleep 1; kill -9 $P1 $P2 $P3 $P4 $P5 $P6 2>/dev/null; wait 2>/dev/null
# executables run directly (not via ros2 run), so these PIDs are the nodes themselves
echo "done offset=$OFF -> $OUT ($(wc -l < $OUT) rows)"
