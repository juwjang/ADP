#!/bin/bash
# 필요 경로: /home/misys/forza_ws/race_stack, /home/misys/EV2_run.sh, /home/misys/EV2_sim_eval.py, /home/misys/EV1_posecmp.py, /tmp/codex_mppi_launch.xml, /tmp/mppi_extra_empty.yaml, /tmp/codex_speed_scaler, /tmp/pkg_h4_stuck 또는 /tmp/pkg_h4_combo. 선택 진단은 INSTALL.md 참조.
# usage: bash ~/EV2_run.sh <이름> [EV2_sim_eval.py 인자...]   (PID kill 정리와 node list 확인은 호출 배치가 한다)
cd ~/forza_ws/race_stack
source ./.activate_forza.sh >/dev/null 2>&1
source /opt/ros/humble/setup.bash; source install/setup.bash
mkdir -p ~/m26
python3 ~/EV2_sim_eval.py --out ~/m26/"$1" "${@:2}"
