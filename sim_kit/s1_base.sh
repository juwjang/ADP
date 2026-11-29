#!/usr/bin/env bash
# 필요 경로: /home/misys/forza_ws/race_stack, /home/misys/EV2_run.sh, /home/misys/EV2_sim_eval.py, /home/misys/EV1_posecmp.py, /tmp/codex_mppi_launch.xml, /tmp/mppi_extra_empty.yaml, /tmp/codex_speed_scaler, /tmp/pkg_h4_stuck 또는 /tmp/pkg_h4_combo. 선택 진단은 INSTALL.md 참조.
# 1단계: 시뮬레이터 + RViz (berlin, pf). 이 창은 계속 켜 둔다. 종료는 Ctrl+C.
cd ~/forza_ws/race_stack || exit 1
source ./.activate_forza.sh >/dev/null 2>&1
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH=/tmp/pkg_h4_stuck:/tmp/codex_speed_scaler:${PYTHONPATH:-}
exec ros2 launch stack_master base_system_launch.xml map_name:=berlin pose_source:=pf
