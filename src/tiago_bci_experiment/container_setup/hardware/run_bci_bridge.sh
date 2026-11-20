#!/usr/bin/env bash
#
# run_bci_bridge.sh -- start the EEG bridge (eeg_ws_bridge.py) on the lab
# machine, on the private lab network, connected to a decoder that streams on
# ws://127.0.0.1:8765 of THIS machine. Run on the lab machine's HOST shell
# (directly, or over SSH from the decoder laptop).
#
#   run_bci_bridge.sh S01 [extra bridge options, e.g. --max-wrong 3]
#
# The decoder laptop reaches 127.0.0.1:8765 here through an SSH reverse tunnel
# it opens itself (BCI Studio does this automatically), e.g. from the laptop:
#   ssh -R 8765:127.0.0.1:8765 LAB_USER@<lab machine IP>
# and the decoder (eegthingy / MIRepNet) listening on the laptop's port 8765.
# Requires: robot session already running (hardware_session.sh experiment).
set -euo pipefail
SUBJECT="${1:?usage: run_bci_bridge.sh SUBJECT [bridge options]}"; shift || true
C=tiago-128-dev
W=/home/user/exchange/tiago_ws
docker exec -it "$C" bash -c "source $W/src/tiago_bci_experiment/container_setup/hardware/bci_lab_env.sh || exit 1; \
  python3 -c 'import websockets' 2>/dev/null || pip3 install --user -q websockets; \
  cd $W/src/tiago_bci_experiment/bci && exec python3 -u eeg_ws_bridge.py --subject '$SUBJECT' --ws ws://127.0.0.1:8765 $*"
