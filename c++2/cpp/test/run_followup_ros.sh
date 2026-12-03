#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
export ADP_TEST_PREFIX=/tmp/adp-followup2-ros ADP_TEST_NONFINITE=1
cd /tmp
colcon --log-base /tmp/adp-acceptance-ros-log build --base-paths /work/c++2/ros/adp_mppi_racer --build-base /tmp/adp-acceptance-ros-build --install-base /tmp/adp-acceptance-ros-install --cmake-args -DADP_A_SOURCE=/work/.refs/a-phase2/c++1/cpp -DBUILD_TESTING=OFF -DADP_ACCEPTANCE_TESTS=ON -DCMAKE_BUILD_TYPE=Release
source /tmp/adp-acceptance-ros-install/setup.bash
ADP_TIMING_PATH=/tmp/adp-followup2-off.csv ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python3 -B /work/c++2/ros/adp_mppi_racer/test/smoke.py off
ADP_TIMING_PATH=/tmp/adp-followup2-y.csv ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python3 -B /work/c++2/ros/adp_mppi_racer/test/smoke.py y

for stage in 0 1 2; do
 ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python3 -B /work/c++2/ros/adp_mppi_racer/test/h3_smoke.py "$stage"
done

ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python3 -B /work/c++2/ros/adp_mppi_racer/test/h3_smoke.py 1 reset
