#!/bin/bash
# 컨테이너 안에서 실행: 하니스를 정해진 위치에 복사하고 MPPI 패키지를 빌드한다.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
cp -f "$HERE"/sim/*.py /home/misys/
cp -f "$HERE"/sim/codex_cpp_launch.xml "$HERE"/sim/mppi_extra_empty.yaml /tmp/
mkdir -p /tmp/codex_speed_scaler && cp -r "$HERE"/sim/codex_speed_scaler/. /tmp/codex_speed_scaler/
cd /home/misys/forza_ws/race_stack
source ./.activate_forza.sh >/dev/null 2>&1
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon --log-base /tmp/noise_ws/log build \
  --base-paths "$HERE"/src/c++2/ros \
  --build-base /tmp/noise_ws/build --install-base /tmp/noise_ws/install \
  --cmake-args -DADP_A_SOURCE="$HERE"/src/c++1/cpp -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
echo "빌드 완료: /tmp/noise_ws/install"
