#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
export OPENBLAS_NUM_THREADS=1
python3 -B /work/c++2/cpp/test/node_parity.py "$1"
