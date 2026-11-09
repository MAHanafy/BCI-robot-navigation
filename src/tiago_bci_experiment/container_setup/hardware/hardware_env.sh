# hardware_env.sh -- ROS network settings for talking to the REAL TIAGo.
#
# SOURCE this (don't execute it) inside the tiago-128-dev container, AFTER
# /opt/pal/alum/setup.bash, in every terminal that needs to see the robot:
#
#     source /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/hardware_env.sh
#
# or just open a ready-made shell from the host with hardware_shell.sh.
#
# WHAT THIS DOES (AND WHY IT IS PAL's OWN METHOD)
# -----------------------------------------------
# Sourcing /opt/pal/alum/setup.bash activates PAL's cyclone_dev_cfg:
# Cyclone DDS restricted to the loopback interface, multicast off,
# unicast discovery with a single peer (localhost), ROS_DOMAIN_ID=1. That
# is why simulation never collides with anything on the network -- and
# why the robot is invisible from a normal shell.
#
# PAL's supported way to reach a robot from this image is
# `pal connection start <robot-ip> <interface> <domain-id>`
# (pal_connection_cli). It builds a Cyclone config from that same PAL
# file with (a) this machine's Wi-Fi interface added and (b) the robot
# added as a unicast discovery peer, and sets ROS_DOMAIN_ID. This file
# calls PAL's own get_cyclone_config_str() to produce the IDENTICAL
# config, but as a sourceable env so it also works in scripts and in
# every terminator pane (PAL's command opens its own nested shell).
#
# NOTHING HERE TOUCHES THE ROBOT. It only changes how THIS machine's ROS
# processes join the network. The domain-ID probe below sends UDP probes
# to the robot's DDS ports (PAL's own find_ros_domain_id) -- read-only.
#
# SETTINGS (override by exporting before sourcing)
#   TIAGO_ROBOT_IP    the robot's DDS address (default 10.68.0.1 -- found on
#                     the first real connection, 2026-11-07: the robot's DDS
#                     lives on 10.68.0.1, NOT the hotspot gateway 10.42.0.1,
#                     which rejects DDS with ICMP port-unreachable)
#   TIAGO_WIFI_IFACE  this machine's Wi-Fi card     (default wlp130s0f0)
#   TIAGO_DOMAIN_ID   the robot's ROS_DOMAIN_ID (default 42, confirmed from
#                     the robot's own SPDP packets 2026-11-07). The cache
#                     file below overrides the default. Do NOT trust PAL's
#                     UDP-probe auto-detect: on this robot it falsely
#                     reported 1.
#
# HOST PREREQUISITES (one-time, on this machine, need sudo -- found 2026-11-07):
#   sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev wlp130s0f0   (not persistent)
#   sudo ufw allow in on wlp130s0f0 from 10.68.0.1 proto udp      (persistent)
# Without the route, replies to 10.68.0.1 leave via Ethernet; without the
# ufw rule, every robot DDS packet is dropped. Either one = silent discovery.

_tiago_ws=/home/user/exchange/tiago_ws
_tiago_cache="${_tiago_ws}/hardware_checks/robot_domain_id"
_tiago_ip="${TIAGO_ROBOT_IP:-10.68.0.1}"
_tiago_if="${TIAGO_WIFI_IFACE:-wlp130s0f0}"
_tiago_pal_xml=/opt/pal/alum/share/cyclone_dev_cfg/config/cyclone_config.xml

_tiago_env_main() {
  if [ ! -f "$_tiago_pal_xml" ]; then
    echo "hardware_env: PAL cyclone_dev_cfg not found -- source /opt/pal/alum/setup.bash first." >&2
    return 1
  fi
  if [ "${PAL_ROBOT_CONNECTED:-0}" = "1" ] && [ -z "${TIAGO_HARDWARE_ENV:-}" ]; then
    echo "hardware_env: this shell is already connected via 'pal connection start' -- nothing to do."
    return 0
  fi

  # 1. link check (same checks pal_connect.sh does)
  if ! ip -4 addr show "$_tiago_if" 2>/dev/null | grep -q 'inet '; then
    echo "hardware_env: $_tiago_if has no IPv4 address -- Wi-Fi not joined to the robot hotspot." >&2
    echo "  On the HOST:  nmcli connection up tiago-128-Hotspot" >&2
    return 1
  fi
  if ! timeout 5 ping -c 1 -I "$_tiago_if" "$_tiago_ip" >/dev/null 2>&1; then
    echo "hardware_env: robot $_tiago_ip not reachable through $_tiago_if." >&2
    echo "  Robot on? Right hotspot? (override with TIAGO_ROBOT_IP=...)" >&2
    return 1
  fi

  # 2. domain ID: env -> cache -> PAL probe
  if [ "$(ip route get "$_tiago_ip" 2>/dev/null | grep -o 'dev [^ ]*' | cut -d' ' -f2)" != "$_tiago_if" ]; then
    echo "hardware_env: traffic to $_tiago_ip would not leave via $_tiago_if. On the HOST run:" >&2
    echo "  sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev $_tiago_if" >&2
    return 1
  fi

  local dom="${TIAGO_DOMAIN_ID:-}" src="TIAGO_DOMAIN_ID"
  if [ -z "$dom" ] && [ -s "$_tiago_cache" ]; then
    dom="$(tr -dc '0-9' < "$_tiago_cache")"; src="cached in $_tiago_cache"
  fi
  if [ -z "$dom" ]; then dom=42; src="default (confirmed from robot traffic 2026-11-07)"; fi
  if [ -z "$dom" ]; then
    echo "hardware_env: probing the robot for its ROS_DOMAIN_ID (PAL find_ros_domain_id, read-only)..."
    dom="$(python3 -c "from pal_connection_cli.api import find_ros_domain_id as f; print(f('$_tiago_ip'))" 2>/dev/null)"
    if [ -z "$dom" ] || [ "$dom" = "-1" ]; then
      echo "hardware_env: could not detect the domain ID. Set it explicitly:" >&2
      echo "  export TIAGO_DOMAIN_ID=<robot's ROS_DOMAIN_ID>   then source this file again" >&2
      return 1
    fi
    mkdir -p "$(dirname "$_tiago_cache")" && echo "$dom" > "$_tiago_cache"
    # docker exec runs as root; hand the file back to the workspace owner
    chown --reference="$_tiago_ws" "$(dirname "$_tiago_cache")" "$_tiago_cache" 2>/dev/null
    src="auto-detected, cached in $_tiago_cache -- confirm it against the robot's docs"
  fi

  # 3. PAL's own config builder
  local cfg
  cfg="$(CYCLONEDDS_URI="$_tiago_pal_xml" python3 -c "
from pal_connection_cli.api import get_cyclone_config_str as g
print(g('$_tiago_ip', '$_tiago_if', '$dom'))")" || {
    echo "hardware_env: PAL get_cyclone_config_str failed." >&2; return 1; }

  export CYCLONEDDS_URI="$cfg"
  export ROS_DOMAIN_ID="$dom"
  export PAL_ROBOT_CONNECTED=1
  export ROS_LOCALHOST_ONLY=0
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export TIAGO_HARDWARE_ENV=1
  export TIAGO_ROBOT_IP="$_tiago_ip"
  export TIAGO_WIFI_IFACE="$_tiago_if"
  ros2 daemon stop >/dev/null 2>&1   # a daemon started under the old config would hide the robot

  echo "hardware_env: connected config for robot $_tiago_ip via $_tiago_if," \
       "ROS_DOMAIN_ID=$dom ($src)"
}

_tiago_env_main
unset -f _tiago_env_main
unset _tiago_ws _tiago_cache _tiago_ip _tiago_if _tiago_pal_xml
