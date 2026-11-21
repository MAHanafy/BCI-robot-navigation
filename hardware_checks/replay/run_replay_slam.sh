#!/usr/bin/env bash
# run_replay_slam.sh -- (inside the container) replay a recorded window through a
# fresh slam_toolbox localizer with the LIVE parameters (dumped to
# /tmp/slam_live.yaml) plus overrides, on a private loopback domain. No robot.
#
#   run_replay_slam.sh DB T0 T1 TAG DOMAIN [key=value ...]
#   e.g. run_replay_slam.sh /tmp/cur.db3 1795224993 1795225175 noloop 89 do_loop_closing=false
# Result: /tmp/replay_TAG.json (+ /tmp/replay_TAG_slam.log)
set -o pipefail
DB="$1"; T0="$2"; T1="$3"; TAG="$4"; DOM="$5"; shift 5
W=/home/user/exchange/tiago_ws; R=$W/hardware_checks/replay
source /opt/pal/alum/setup.bash; set -u
export ROS_DOMAIN_ID=$DOM RMW_IMPLEMENTATION=rmw_cyclonedds_cpp \
       CYCLONEDDS_URI=/opt/pal/alum/share/cyclone_dev_cfg/config/cyclone_config.xml   # loopback only
read -r X Y TH < <(python3 $R/replay_slam.py init "$DB" "$T0")
TAG="$TAG" python3 - "$X" "$Y" "$TH" "$@" <<'PY'
import sys, yaml
x, y, th = map(float, sys.argv[1:4])
d = yaml.safe_load(open('/tmp/slam_live.yaml'))
p = list(d.values())[0]['ros__parameters']
p = {k: v for k, v in p.items() if v is not None and k not in ('map_start_at_dock', 'qos_overrides')}
p.update({'map_start_pose': [x, y, th], 'use_sim_time': True})
for kv in sys.argv[4:]:
    k, v = kv.split('=', 1)
    p[k] = yaml.safe_load(v)
import os
yaml.safe_dump({'/**': {'ros__parameters': p}}, open(f"/tmp/replay_params_{os.environ['TAG']}.yaml", 'w'))
print('start pose', x, y, th, 'overrides', sys.argv[4:])
PY
PF=/tmp/replay_params_${TAG}.yaml
/opt/ros/humble/lib/slam_toolbox/localization_slam_toolbox_node --ros-args -r __node:=slam_toolbox \
    --params-file "$PF" > /tmp/replay_${TAG}_slam.log 2>&1 & SP=$!
sleep 10
FREEZE="${FREEZE:-}" LASER_ODOM="${LASER_ODOM:-}" python3 $R/replay_slam.py play "$DB" "$T0" "$T1" /tmp/replay_${TAG}.json \
    $W/src/config/maps/${SCORE_MAP:-hardware_room_v2_1120}.yaml
kill -INT $SP 2>/dev/null; sleep 2; kill -9 $SP 2>/dev/null; wait 2>/dev/null
