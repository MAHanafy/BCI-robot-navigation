# bci_lab_env.sh -- SOURCE this inside the tiago-128-dev container to put a
# BCI process (eeg_ws_bridge.py, mi_bci.py robot) on OUR private lab network
# (ROS domain 77), next to the coordinator. Never the robot's domain (42).
#
# BCI Studio (Mourad's eegthingy-new) settings for the TIAGo robot session:
#   Lab computer      : LAB_USER@<this machine's IP>
#   Container         : tiago-128-dev
#   ROS workspace     : /home/user/exchange/tiago_ws
#   ROS setup         : /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/bci_lab_env.sh
#   ROS domain        : 77   (lab_env.sh sets 77 anyway; BCI Studio's default 99 is the simulation domain)
source /opt/pal/alum/setup.bash
[ -f /home/user/exchange/tiago_ws/install/setup.bash ] && source /home/user/exchange/tiago_ws/install/setup.bash
unset TIAGO_LAB_ENV
source /home/user/exchange/tiago_ws/src/tiago_bci_experiment/container_setup/hardware/lab_env.sh >/dev/null
# lab_env.sh's own status is lost (it ends with unset), so check what it set.
if [ "${TIAGO_LAB_ENV:-}" != 1 ] || [ "${ROS_DOMAIN_ID:-}" != "${TIAGO_LAB_DOMAIN:-x}" ]; then
  echo "bci_lab_env: robot link not ready (see lab_env messages above); not starting the BCI" >&2
  return 1 2>/dev/null || exit 1
fi
echo "bci_lab_env: lab network, ROS_DOMAIN_ID=$ROS_DOMAIN_ID (robot domain $TIAGO_ROBOT_DOMAIN is never joined)" >&2
