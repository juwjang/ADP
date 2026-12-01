#!/usr/bin/env bash
# Run in the existing ROS development container; retain ROS Python overlays.
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
cd "$1"
export PYTHONPATH="$PWD:${PYTHONPATH}"
export PYTHONDONTWRITEBYTECODE=1
python3 -m pytest -q -rs -p no:cacheprovider test
