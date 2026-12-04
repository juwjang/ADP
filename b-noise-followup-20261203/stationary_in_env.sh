#!/usr/bin/env bash
set -eo pipefail
cd /home/misys/forza_ws/race_stack
source ./.activate_forza.sh
source /opt/ros/humble/setup.bash
source install/setup.bash
source /tmp/noise_ws/install/setup.bash
export ROS_DOMAIN_ID=37 ROS_LOCALHOST_ONLY=1 OPENBLAS_NUM_THREADS=1
exec python3 /tools/audit_stationary.py "$@"
