#!/bin/bash
# 사용법: bash run.sh <결과폴더> <장애물seed> <MPPI seed> [랩=10] [장애물수=3]
# 결과폴더는 아직 없는 경로여야 한다.
OUT=$1; OSEED=$2; MSEED=$3; LAPS=${4:-10}; NOBS=${5:-3}
if [ -z "$MSEED" ]; then echo "사용법: bash run.sh <결과폴더> <장애물seed> <MPPI seed> [랩] [장애물수]"; exit 1; fi
HERE=$(cd "$(dirname "$0")" && pwd)
cd /home/misys/forza_ws/race_stack || exit 1
source ./.activate_forza.sh >/dev/null 2>&1
source /opt/ros/humble/setup.bash
source install/setup.bash
source /tmp/noise_ws/install/setup.bash
export ROS_DOMAIN_ID=37
PARAMS=$(sed -n 's/^    \([a-z0-9_]*\): \(.*\)$/\1=\2/p' "$HERE"/config/setting_c.yaml | paste -sd,)
python3 /home/misys/EV2s_sim_eval.py --out "$OUT" --pkg /tmp --obstacles "$NOBS" --seed "$OSEED" \
  --laps "$LAPS" --seconds 200 --scale 0.7 --blas-threads 1 --alat 8.0 --exploration 0.2 \
  --mppi-params "$PARAMS,seed=$MSEED" --record
