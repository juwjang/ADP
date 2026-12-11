#!/usr/bin/env bash
set -eo pipefail
base=/home/misys/shared_dir/adp-joint-20261201
pkg="$base/b2/c++2/ros/adp_mppi_racer"
export PYTHONDONTWRITEBYTECODE=1 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
mkdir "$OUT/ros"
cd "$OUT/ros"
export ROS_LOG_DIR="$PWD/logs" MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base "$PWD/colcon-log" build --base-paths "$pkg" --build-base "$PWD/build" --install-base "$PWD/install" --cmake-args "-DADP_A_SOURCE=$base/a2/c++1/cpp" -DBUILD_TESTING=OFF -DCMAKE_CXX_STANDARD=17 -DCMAKE_BUILD_TYPE=Release '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG -fno-fast-math -ffp-contract=off' -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source "$PWD/install/setup.bash"
ros2 pkg prefix adp_mppi_racer
for mode in off y; do
  mkdir -p "$mode/test"
  ln -s "$pkg/config" "$mode/config"
  sed -e "s@/tmp/adp-ros-callback.csv@$PWD/$mode/callback.csv@g" -e "s@/tmp/adp-ros-smoke-node.log@$PWD/$mode/node.log@g" "$pkg/test/smoke.py" > "$mode/test/smoke.py"
  domain=82
  if [[ $mode == y ]]; then domain=83; fi
  ROS_DOMAIN_ID=$domain python3 -B "$mode/test/smoke.py" "$mode" | tee "$mode/smoke.log"
done
