#!/usr/bin/env bash
# 필요 경로: /home/misys/forza_ws/race_stack, /home/misys/EV2_run.sh, /home/misys/EV2_sim_eval.py, /home/misys/EV1_posecmp.py, /tmp/codex_mppi_launch.xml, /tmp/mppi_extra_empty.yaml, /tmp/codex_speed_scaler, /tmp/pkg_h4_stuck 또는 /tmp/pkg_h4_combo. 선택 진단은 INSTALL.md 참조.
# 헤어핀 장애물(seed 2026, 장애물 3, 3랩) 장면 재현 + 마진 변경 비교. 직렬, 판당 약 1.5분.
# 사용법: bash ~/manual/scene_ab.sh TAG   (결과: ~/m26/SA_TAG_*)
TAG="${1:?TAG 필요}"
BASE='bounds_margin=0.25,steer_lpf_alpha=0.5,speed_lookahead_steps=6,k_accel=2.5,k_brake=6.0,pp_fraction=0.25,a_lat_max=8.0,w_speed=2.0,exploration_fraction=0.2,shield_speed=1.5,speed_lookahead_vmin=1.0,w_near=30.0,obs_margin_d=0.4,w_d=30.0,yaw_understeer=0.0,model_st_substeps=2,sigma_curv_gain=3.0,sigma_steer=0.08,sigma_accel=1.0,raw_obstacles=1,raw_confirm_frames=3,raw_min_size=0.0,grp_plan=1,grp_clearance=1,grp_switch=1,grp_switch_lock=3.0,shield_stuck_escape=1,gpu=0,samples=1024'
# 변형: 이름|덮어쓸 키=값(쉼표)
VARIANTS=(
  "S0a|"
  "S0b|"
  "S1|obs_margin_d=0.25"
  "S2|bounds_margin=0.15"
  "S3|obs_margin_d=0.25,bounds_margin=0.15"
)
[ -n "${SCENE_VARIANTS:-}" ] && IFS=';' read -r -a VARIANTS <<< "$SCENE_VARIANTS"

busy() { pgrep -f "gym_bridge|rviz2|mppi_racer/mppi_racer|race_manager/scorer" >/dev/null; }
# 판이 끝난 뒤 종료 신호를 무시하고 부모 없이(ppid 1) 남는 레이스 스택 노드를 정리한다.
# 이 노드들이 쌓이면 새 MPPI 노드가 시작 단계에서 멈춘다.
reap_orphans() {
  local pids
  pids=$(ps -eo pid,ppid,args | awk '$2==1 && /(perception\/lib\/perception\/tracking|perception_cpp\/lib\/perception_cpp\/detect|mppi_racer\/lib\/mppi_racer\/mppi_racer|f1tenth_gym_ros\/lib\/f1tenth_gym_ros\/gym_bridge)/ && !/awk/ {print $1}')
  [ -z "$pids" ] && return 0
  for p in $pids; do kill -INT "$p" 2>/dev/null; done
  sleep 3
  for p in $pids; do kill -0 "$p" 2>/dev/null && kill -KILL "$p" 2>/dev/null; done
  return 0
}
reap_orphans
# 살아 있는 프로세스가 하나도 쓰지 않는 Fast DDS 공유 메모리 찌꺼기만 지운다(쌓이면 새 노드가 시작 단계에서 멈춘다).
clean_shm() {
  if [ -z "$(grep -l 'fastrtps_' /proc/[0-9]*/maps 2>/dev/null)" ]; then
    rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_* 2>/dev/null
  fi
}
clean_shm
if busy; then echo "이미 시뮬 관련 프로세스가 있어 시작하지 않습니다(다른 주행을 먼저 종료하세요)"; exit 1; fi

mk() { python3 - "$BASE" "$1" <<'PY'
import sys
d = dict(x.split('=') for x in sys.argv[1].split(','))
if sys.argv[2]:
    for x in sys.argv[2].split(','):
        k, v = x.split('='); d[k] = v
print(','.join(k + '=' + v for k, v in d.items()))
PY
}

for item in "${VARIANTS[@]}"; do
  IFS='|' read -r name ov pkg seed obs <<< "$item"
  pkg="${pkg:-/tmp/pkg_h4_stuck}"; seed="${seed:-2026}"; obs="${obs:-3}"
  params="$(mk "$ov")"
  out="SA_${TAG}_${name}"
  echo "=== $out  (덮어쓰기: ${ov:-없음}, pkg: $pkg, seed $seed, obs $obs)  $(date +%T)"
  # 오래 떠 있는 ros2 데몬은 speed_scaler 를 못 찾는 설정 오류(setup_error)를 만든다: 판마다 도메인 37 데몬을 새로 시작한다.
  ( source /opt/ros/humble/setup.bash 2>/dev/null; ROS_DOMAIN_ID=37 ros2 daemon stop >/dev/null 2>&1 ) || true
  bash ~/EV2_run.sh "$out" --pkg "$pkg" --obstacles "$obs" --seed "$seed" --laps "${LAPS:-3}" --seconds "${SECS:-60}" ${RECORD:+--record} --scale "${SCALE:-0.7}" --blas-threads 1 --mppi-params "$params" > ~/m26/"$out".batch.log 2>&1
  sleep 2; reap_orphans
  for i in $(seq 1 12); do busy || break; sleep 2; done
  if busy; then echo "이전 판 프로세스가 남아 중단합니다(수동 확인 필요)"; break; fi
  sleep 3
done

python3 - "$TAG" <<'PY'
import glob, json, os, csv, sys
tag = sys.argv[1]
print("\n판 | 종료사유 | 완료랩 | 충돌(장애물/벽) | 랩시간 | 마지막 5초 평균속도")
for d in sorted(glob.glob(os.path.expanduser(f"~/m26/SA_{tag}_*/"))):
    name = os.path.basename(d.rstrip('/'))
    try: reason = json.load(open(d + 'run.json'))['reason']
    except Exception: reason = '?'
    rr = sorted(glob.glob(d + 'race_result_*.json'))
    laps = col = '?'; lt = ''
    if rr:
        j = json.load(open(rr[-1]))
        laps = j['laps_completed']; c = j['collisions']; col = f"{c['obstacle']}/{c['wall']}"
        lt = ' '.join(f"{x['time']:.1f}" for x in j['laps'])
    v = '?'
    try:
        rows = list(csv.DictReader(open(d + 'trace.csv')))[-200:]
        v = f"{sum(float(r['v']) for r in rows)/len(rows):.2f}"
    except Exception: pass
    print(f"{name} | {reason} | {laps} | {col} | {lt} | {v}")
PY
