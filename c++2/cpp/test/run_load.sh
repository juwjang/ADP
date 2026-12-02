#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
source /tmp/adp-acceptance-ros-install/setup.bash
export OPENBLAS_NUM_THREADS=1 ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1
for count in 0 1 3 5; do
 ADP_TIMING_PATH=/tmp/adp-load-final-$count.csv python3 -B /work/c++2/ros/adp_mppi_racer/test/load.py "$count" > /tmp/adp-load-final-$count.log 2>&1
 python3 -B /work/c++2/ros/adp_mppi_racer/test/timing_summary.py /tmp/adp-load-final-$count.csv > /tmp/adp-load-final-$count-summary.json
done
