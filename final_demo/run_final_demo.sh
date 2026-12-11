#!/bin/bash
# run_final_demo.sh 설치·실행 검증은 주성호 담당
# ADP 17조 최종 데모 실행: 시뮬(Berlin) + PF 측위 + 인식 + MPPI 플래너·제어기 + race manager.
# 사용: bash /home/misys/run_final_demo.sh <장애물 수> [seed]
#   예) bash /home/misys/run_final_demo.sh 5 2026
# RViz 창은 이 스크립트가 띄우지 않는다. 1번 기본 시스템 launch가 포함하는 시뮬레이터 브리지
#   (f1tenth_gym_ros/launch/gym_bridge_launch.py, 수업 파일)가 forza_rviz.rviz로 하나를 늘 띄운다.
#   화면(X11)이 없는 컨테이너에서는 그 RViz만 꺼지고 주행은 그대로 된다.
# 끝내기: 이 터미널에서 Ctrl+C (띄운 노드를 모두 정리한다).
# 순서와 값은 12/9 시뮬 확인 하니스와 같다: 기본 시스템 → 속도 0 → 맵 활성 확인 → 출발 위치 지정(/initialpose)
#   → race manager → 속도 배율 1.0 → MPPI·인식.

OBS=${1:?"장애물 수를 주세요. 예: bash /home/misys/run_final_demo.sh 5 2026"}
SEED=${2:--1}
# 예전 옵션 --no-rviz는 받아만 두고 무시한다(seed 자리에 와도 무작위 seed로 처리).
for a in "$@"; do [ "$a" = "--no-rviz" ] && echo "[데모] --no-rviz는 이제 효과가 없습니다(RViz는 시뮬레이터 브리지가 띄움)"; done
[ "$SEED" = "--no-rviz" ] && SEED=-1
HOME_DIR=/home/misys
RS=$HOME_DIR/forza_ws/race_stack
PKG=$HOME_DIR/ADP/final_demo
WS=$HOME_DIR/adp_ws
LOG=$HOME_DIR/final_demo_logs/$(date +%Y%m%d_%H%M%S)_obs${OBS}
mkdir -p "$LOG"

set +u
source /opt/ros/humble/setup.bash
cd "$RS" && source ./.activate_forza.sh >/dev/null 2>&1
source "$RS/install/setup.bash"
source "$WS/install/setup.bash"
cd "$HOME_DIR"

PIDS=()
start() {  # $1 로그 이름, 나머지 명령. 새 프로세스 그룹으로 띄워 Ctrl+C 때 한꺼번에 끈다.
  local name=$1; shift
  setsid "$@" > "$LOG/$name.log" 2>&1 &
  PIDS+=($!)
  echo "[데모] 시작: $name (로그 $LOG/$name.log)"
}
stop_all() {
  echo "[데모] 정리 중..."
  for p in "${PIDS[@]}"; do kill -INT -"$p" 2>/dev/null; done
  sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -"$p" 2>/dev/null; done
  echo "[데모] 끝. 로그: $LOG"
}
trap 'stop_all; exit 0' INT TERM

param_set() {  # 노드 파라미터를 성공할 때까지 몇 번 시도
  for _ in $(seq 1 15); do
    ros2 param set "$1" "$2" "$3" 2>/dev/null | grep -qi successful && return 0
    sleep 2
  done
  echo "[데모] 실패: ros2 param set $1 $2 $3"; return 1
}

# 1. 기본 시스템(시뮬, 측위, 상태 추정, 레이스라인, 속도 배율)
start base ros2 launch "$PKG/launch/adp_base_system_launch.xml" map_name:=berlin pose_source:=pf
param_set /speed_scaler global_limit 0.0 || { stop_all; exit 1; }   # 준비될 때까지 차를 세워 둔다

# 2. 맵 활성 확인
for _ in $(seq 1 30); do
  ros2 lifecycle get /map_server 2>/dev/null | grep -q active && grep -q "Done loading map" "$LOG/base.log" && break
  sleep 2
done
echo "[데모] 맵 준비됨"

# 3. 출발 위치 지정(RViz 2D Pose Estimate와 같은 /initialpose). 위치는 시뮬레이터가 차를 놓은 곳(/bridge 의 sx, sy, stheta,
#    없으면 sim.yaml)에서 읽는다. PF 추정이 그 위치로 모일 때까지 다시 보낸다.
#    확인은 PF 출력만 쓴다(GT를 쓰지 않음).
python3 "$PKG/tools/init_pose.py" || { echo "[데모] 출발 위치 지정 실패"; stop_all; exit 1; }

# 4. race manager(장애물 배치와 채점)
start race ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=$SEED num_obstacles:=$OBS log_dir:=$LOG
sleep 4

# 5. 속도 배율 1.0(레이스라인 속도 그대로), 6. MPPI 플래너·제어기와 인식
param_set /speed_scaler global_limit 1.0 || { stop_all; exit 1; }
start mppi ros2 launch "$PKG/launch/final_demo_mppi.launch.xml" log_path:=$LOG/trace.csv profile_path:=$LOG/profile.csv

echo "[데모] 주행 중. 장애물 $OBS개, seed $SEED. 끝내려면 Ctrl+C."
wait
