#!/usr/bin/env bash
# 필요 경로: /home/misys/forza_ws/race_stack, /home/misys/EV2_run.sh, /home/misys/EV2_sim_eval.py, /home/misys/EV1_posecmp.py, /tmp/codex_mppi_launch.xml, /tmp/mppi_extra_empty.yaml, /tmp/codex_speed_scaler, /tmp/pkg_h4_stuck 또는 /tmp/pkg_h4_combo. 선택 진단은 INSTALL.md 참조.
# 2단계: 속도 0으로 대기 -> (사용자가 RViz에서 2D Pose Estimate) -> Enter -> 주행 시작.
# 사용법: bash ~/manual/s2_drive.sh [장애물수=3] [seed=2026]
OBS="${1:-3}"
SEED="${2:-2026}"
MODE="${3:-base}"   # base | squeeze | merge | combo
EXTRA=""
case "$MODE" in
  squeeze) PKG=/tmp/pkg_h4_squeeze; EXTRA="margin_squeeze=1" ;;
  merge)   PKG=/tmp/pkg_h4_merge;   EXTRA="grp_merge=1" ;;
  combo)   PKG=/tmp/pkg_h4_combo;   EXTRA="grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_c_min=0.08" ;;
  y)       PKG=/tmp/pkg_h4_combo;   EXTRA="grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_cl_w=50.0,grp_c_min=0.05,squeeze_floor_d=0.05,bounds_margin=0.08" ;;
  *)       PKG=/tmp/pkg_h4_stuck ;;
esac
echo "모드: $MODE  패키지: $PKG  장애물 $OBS  seed $SEED"
SCALE=0.7
cd ~/forza_ws/race_stack || exit 1
source ./.activate_forza.sh >/dev/null 2>&1
source /opt/ros/humble/setup.bash
source install/setup.bash
export PYTHONPATH=$PKG:/tmp/codex_speed_scaler:${PYTHONPATH:-}

PARAMS='bounds_margin=0.25,steer_lpf_alpha=0.5,speed_lookahead_steps=6,k_accel=2.5,k_brake=6.0,pp_fraction=0.25,a_lat_max=8.0,w_speed=2.0,exploration_fraction=0.2,shield_speed=1.5,speed_lookahead_vmin=1.0,w_near=30.0,obs_margin_d=0.4,w_d=30.0,yaw_understeer=0.0,model_st_substeps=2,sigma_curv_gain=3.0,sigma_steer=0.08,sigma_accel=1.0,raw_obstacles=1,raw_confirm_frames=3,raw_min_size=0.0,grp_plan=1,grp_clearance=1,grp_switch=1,grp_switch_lock=3.0,shield_stuck_escape=1,gpu=0,samples=1024'
if [ -n "$EXTRA" ]; then PARAMS="$PARAMS,$EXTRA"; fi
OUT="$HOME/forza_ws/race_stack/log/drive_${MODE}_s${SEED}_o${OBS}_$(date +%m%d_%H%M%S)"
START_REF="$(mktemp)"
mkdir -p "$OUT" || exit 1
python3 - "$PARAMS" "$OUT/extra_params.yaml" <<'PY'
import sys
kv = list(dict(x.split('=') for x in sys.argv[1].split(',')).items())   # 중복 키는 뒤의 값이 이긴다
def f(v):
    try:
        return float(v) if ('.' in v or 'e' in v) else int(v)
    except ValueError:
        return '"' + v + '"'
body = "\n".join("    %s: %s" % (k, f(v)) for k, v in kv)
open(sys.argv[2], 'w').write('mppi_racer:\n  ros__parameters:\n' + body + '\n')
PY

PIDS=()
# 시뮬 브리지는 마지막 /drive 명령을 유지하므로, 정지 명령(속도 0)을 직접 보내 차를 세운다.
zero_drive() {
  timeout 6 ros2 topic pub -t 40 -r 20 /drive ackermann_msgs/msg/AckermannDriveStamped '{drive: {speed: 0.0, steering_angle: 0.0}}' >/dev/null 2>&1
}
CLEANED=0
cleanup() {
  [ "$CLEANED" = 1 ] && return
  CLEANED=1
  # 이번 스크립트가 띄운 프로세스 그룹만 종료(launch 자식 포함)
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null || kill -TERM "$p" 2>/dev/null; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  ros2 param set /speed_scaler global_limit 0.0 >/dev/null 2>&1
  zero_drive
  echo "차에 정지 명령을 보냈습니다(속도 제한 0)."
  # 이번 주행에서 새로 생긴 채점 결과(json/png)를 로그 폴더에 복사
  find "$HOME/forza_ws/race_stack/race_result" -maxdepth 1 -type f -newer "$START_REF" -exec cp -n {} "$OUT"/ \; 2>/dev/null
  rm -f "$START_REF"
  echo "정리 완료. 주행 로그 폴더: $OUT"
}
trap cleanup EXIT INT TERM

echo "속도 제한을 0으로 맞추는 중..."
ok=0
for i in $(seq 1 30); do
  if ros2 param set /speed_scaler global_limit 0.0 2>&1 | grep -qi successful; then ok=1; break; fi
  sleep 2
done
if [ "$ok" != 1 ]; then echo "speed_scaler를 찾지 못함: 1단계(base)가 떠 있는지 확인"; exit 1; fi
zero_drive
echo "속도 제한 0 확인(정지 명령 전송). 지금 RViz에서 2D Pose Estimate로 차를 기준선 위에 찍으세요."
echo "찍고 3초쯤 지난 뒤 Enter를 누르면 주행이 시작됩니다 (장애물 ${OBS}개, seed ${SEED}, 속도 ${SCALE})."
read -r _

setsid ros2 launch race_manager race_manager_launch.xml map_name:=berlin seed:=${SEED} num_obstacles:=${OBS} plot:=true > "$OUT/race.log" 2>&1 &
PIDS+=($!)
sleep 4
ros2 param set /speed_scaler global_limit ${SCALE}
setsid ros2 launch /tmp/codex_mppi_launch.xml seed:=2026 blas_threads:=1 a_lat_max:=6.0 k_accel:=4.755 k_brake:=19.02 extra_params:="$OUT/extra_params.yaml" exploration_fraction:=0.0 profile_path:="$OUT/profile.csv" log_path:="$OUT/trace.csv" > "$OUT/mppi.log" 2>&1 &
PIDS+=($!)
echo "채점 결과: ~/forza_ws/race_stack/race_result/ (실시간 리포트가 따라감), 주행 로그: $OUT (종료 시 채점 결과도 복사)"
echo "주행 시작. 로그: $OUT/mppi.log  /  $OUT/race.log   멈추려면 Ctrl+C"
wait
