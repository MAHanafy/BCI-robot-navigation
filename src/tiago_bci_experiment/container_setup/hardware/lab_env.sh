# lab_env.sh -- put this shell on the PRIVATE lab network, for working
# with the real robot. SOURCE it after /opt/pal/alum/setup.bash
# (hardware_shell.sh does all of this for you).
#
# Since 2026-11-07, only lab_bridge.py joins the robot's ROS network. Every
# other program we run (mapping, Nav2, RViz, the experiment, the keyboard
# terminal, teleop) lives on a private DDS domain that exists only inside this
# machine: PAL's loopback-only Cyclone config, domain TIAGO_LAB_DOMAIN
# (default 77). See lab_bridge.py for why. With dozens of our processes on
# the robot's network, discovery traffic alone took the Wi-Fi round trip from
# ~3 ms to ~170 ms.
#
# This file also checks the robot link, because the bridge (started by
# hardware_nav.launch.py from a shell like this) needs it.
#
# For read-only checks ON the robot's network, use preflight.sh. It
# switches to the robot domain for that one command only.

_tl_ws=/home/user/exchange/tiago_ws
_tl_pal_xml=/opt/pal/alum/share/cyclone_dev_cfg/config/cyclone_config.xml
_tl_ip="${TIAGO_ROBOT_IP:-10.68.0.1}"
_tl_if="${TIAGO_WIFI_IFACE:-wlp130s0f0}"

_tiago_lab_main() {
  if [ ! -f "$_tl_pal_xml" ]; then
    echo "lab_env: PAL cyclone_dev_cfg not found -- source /opt/pal/alum/setup.bash first." >&2
    return 1
  fi
  if ! ip -4 addr show "$_tl_if" 2>/dev/null | grep -q 'inet '; then
    echo "lab_env: $_tl_if has no IPv4 address. On the HOST: nmcli connection up tiago-128-Hotspot" >&2
    return 1
  fi
  if [ "$(ip route get "$_tl_ip" 2>/dev/null | grep -o 'dev [^ ]*' | cut -d' ' -f2)" != "$_tl_if" ]; then
    echo "lab_env: traffic to $_tl_ip would not leave via $_tl_if. On the HOST run:" >&2
    echo "  sudo ip route add 10.68.0.0/24 via 10.42.0.1 dev $_tl_if" >&2
    return 1
  fi
  if ! timeout 5 ping -c 1 -I "$_tl_if" "$_tl_ip" >/dev/null 2>&1; then
    echo "lab_env: robot $_tl_ip not answering through $_tl_if (robot on?)." >&2
    return 1
  fi

  local robot_dom="${TIAGO_DOMAIN_ID:-}"
  [ -z "$robot_dom" ] && [ -s "$_tl_ws/hardware_checks/robot_domain_id" ] && \
    robot_dom="$(tr -dc '0-9' < "$_tl_ws/hardware_checks/robot_domain_id")"
  [ -z "$robot_dom" ] && robot_dom=42
  local lab_dom="${TIAGO_LAB_DOMAIN:-77}"
  if [ "$lab_dom" = "$robot_dom" ]; then
    echo "lab_env: lab domain must differ from the robot's ($robot_dom)." >&2
    return 1
  fi

  # PAL's loopback-only config, on the lab domain. Nothing here reaches Wi-Fi.
  export CYCLONEDDS_URI="$_tl_pal_xml"
  export ROS_DOMAIN_ID="$lab_dom"
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export PAL_ROBOT_CONNECTED=0
  unset TIAGO_HARDWARE_ENV
  export TIAGO_LAB_ENV=1
  export TIAGO_LAB_DOMAIN="$lab_dom"
  export TIAGO_ROBOT_DOMAIN="$robot_dom"
  export TIAGO_ROBOT_IP="$_tl_ip"
  export TIAGO_WIFI_IFACE="$_tl_if"
  ros2 daemon stop >/dev/null 2>&1
  echo "lab_env: private lab network (domain $lab_dom, this machine only). Robot $_tl_ip reachable;" \
       "robot domain $robot_dom is reached only through lab_bridge."
}

_tiago_lab_main
unset -f _tiago_lab_main
unset _tl_ws _tl_pal_xml _tl_ip _tl_if
