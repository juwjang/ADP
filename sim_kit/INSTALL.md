# 시험 묶음 설치와 실행

아래 명령은 제공된 파일의 경로와 스크립트 인자를 대조해 작성했다. **컨테이너 빌드와 실행은 미검증**이다. 저장소를 컨테이너의 `~/ADP`에 둔 경우이며, 다른 위치라면 첫 줄의 경로를 바꾼다. 수업 제공 `misys:forza_full`의 기본 race_stack이 필요하다.

## 설치

```bash
export ADP_REPO="$HOME/ADP"
cd ~/forza_ws/race_stack
mkdir -p planner/mppi_racer
cp -a "$ADP_REPO/mppi/mppi_racer/." planner/mppi_racer/
cp "$ADP_REPO/mppi/race_stack_patches/stack_master/launch/mppi_launch.xml" stack_master/launch/
patch -p1 --dry-run < "$ADP_REPO/mppi/race_stack_patches/0321efb-speed_scaler.patch"
patch -p1 < "$ADP_REPO/mppi/race_stack_patches/0321efb-speed_scaler.patch"
source ./.activate_forza.sh
source /opt/ros/humble/setup.bash
colcon build --packages-select mppi_racer speed_scaler
source install/setup.bash
```

패치 dry-run이 실패하면 기존 파일과 패치 내용을 확인한다. 위 패키지 선택 빌드 및 기본 이미지의 빌드 의존성은 미검증이다. 원래 패키지를 덮어쓰는 상황이면 먼저 내용을 확인한다.

```bash
cp "$ADP_REPO/sim_kit/codex_mppi_launch.xml" /tmp/codex_mppi_launch.xml
cp "$ADP_REPO/sim_kit/mppi_extra_empty.yaml" /tmp/mppi_extra_empty.yaml
cp -a "$ADP_REPO/sim_kit/codex_speed_scaler" /tmp/codex_speed_scaler
mkdir -p /tmp/pkg_h4_combo ~/manual ~/m26
cp -a "$ADP_REPO/mppi/phase2/mppi_racer" /tmp/pkg_h4_combo/
cp -a "$ADP_REPO/mppi/phase2/test" /tmp/pkg_h4_combo/
cp "$ADP_REPO/sim_kit/EV2_run.sh" "$ADP_REPO/sim_kit/EV2_sim_eval.py" "$ADP_REPO/sim_kit/EV1_posecmp.py" "$ADP_REPO/sim_kit/EV1_score.py" ~/
cp "$ADP_REPO/sim_kit/scene_ab.sh" "$ADP_REPO/sim_kit/s1_base.sh" "$ADP_REPO/sim_kit/s2_drive_e.sh" ~/manual/
export PYTHONPATH=/tmp/pkg_h4_combo:/tmp/codex_speed_scaler:${PYTHONPATH:-}
```

하니스는 `/home/misys/EV1_posecmp.py`를 직접 호출하므로 위 `~`는 `/home/misys`여야 한다. `--pkg /tmp/pkg_h4_combo`는 실행기에서 PYTHONPATH 맨 앞에 해당 소스를 넣는다. 기본 `s1_base.sh`와 `scene_ab.sh`는 `/tmp/pkg_h4_stuck`을 참조하므로 기본 패키지도 필요할 때 `mkdir -p /tmp/pkg_h4_stuck; cp -a "$ADP_REPO/mppi/mppi_racer/mppi_racer" /tmp/pkg_h4_stuck/`으로 배치한다. `--stamps`는 이 묶음에 없는 `/home/misys/DC1_stamps.py`, `--pf-v2`는 별도 `/tmp/pf_v2`를 요구한다. 둘 다 여기서는 사용하지 않는다.

## 한 판과 여러 판

설정 Y는 기존 설정 위 덮어쓰기다. 다음 BASE는 `scene_ab.sh` 원본의 설정이고, YSET은 `PHASE2.md`에 기록된 값이다. 실수 파라미터는 `50.0`처럼 소수로 쓴다. 정수로 넘기면 ROS 타입 불일치로 노드가 죽을 수 있다. `scene_ab.sh`의 병합 함수는 뒤쪽 값을 우선한다.

```bash
BASE='bounds_margin=0.25,steer_lpf_alpha=0.5,speed_lookahead_steps=6,k_accel=2.5,k_brake=6.0,pp_fraction=0.25,a_lat_max=8.0,w_speed=2.0,exploration_fraction=0.2,shield_speed=1.5,speed_lookahead_vmin=1.0,w_near=30.0,obs_margin_d=0.4,w_d=30.0,yaw_understeer=0.0,model_st_substeps=2,sigma_curv_gain=3.0,sigma_steer=0.08,sigma_accel=1.0,raw_obstacles=1,raw_confirm_frames=3,raw_min_size=0.0,grp_plan=1,grp_clearance=1,grp_switch=1,grp_switch_lock=3.0,shield_stuck_escape=1,gpu=0,samples=1024'
YSET='grp_merge=1,margin_squeeze=1,grp_ramp_k=1,grp_cl_w=50.0,grp_c_min=0.05,squeeze_floor_d=0.05,bounds_margin=0.08'
PARAMS=$(python3 - "$BASE" "$YSET" <<'PY'
import sys
d = dict(item.split('=', 1) for group in sys.argv[1:] for item in group.split(','))
print(','.join(k + '=' + v for k, v in d.items()))
PY
)
ROS_DOMAIN_ID=37 ros2 daemon stop
bash ~/EV2_run.sh example_y --pkg /tmp/pkg_h4_combo --obstacles 3 --seed 2026 --laps 3 --seconds 60 --scale 0.7 --blas-threads 1 --mppi-params "$PARAMS"
SCENE_VARIANTS="run1|$YSET|/tmp/pkg_h4_combo|2026|3;run2|$YSET|/tmp/pkg_h4_combo|2026|3" SCALE=0.7 LAPS=3 SECS=60 bash ~/manual/scene_ab.sh example
```

각 출력 이름은 기존 디렉터리와 중복되면 실패한다. 명령은 미실행이며 사용자 환경의 ROS 패키지, 경로 및 파라미터 호환성은 확인되지 않았다. 기록된 설정 Y 결과와 한계는 [2단계 문서](../docs/handover/phase2/PHASE2.md) 참조.

## 결과와 종료 정리

`~/m26/<이름>/run.json`의 `reason`: `laps_done`은 지정 랩 도달, `collision`은 벽 또는 장애물 접촉, `time_limit`은 제한 시간 종료, `setup_error`는 시뮬 시작 절차 실패다. setup_error는 주행 성능 분모에서 제외하고 사유를 `exception.txt`, `base.log`, `mppi.log` 등에서 기록한다. `init_failed`와 `launch_exited`도 따로 기록한다. `race_result_*.json`의 랩과 벽/장애물 충돌, `trace.csv`, 로그를 함께 확인한다.

오래된 ROS 데몬은 시작 오류를 유발할 수 있어 판마다 `ROS_DOMAIN_ID=37 ros2 daemon stop`을 실행한다. `scene_ab.sh`는 이를 수행한다. 종료 신호를 무시하는 tracking 및 mppi_racer 고아 노드가 남을 수 있다. `scene_ab.sh`의 `reap_orphans`는 부모 PID 1인 해당 노드 등을 INT 후 필요하면 KILL한다. 다른 사람의 작업이나 실행 중인 프로세스에 영향을 주지 않도록 PID와 소유자를 먼저 확인한다. KILL 뒤 `/dev/shm/fastrtps_*`, `/dev/shm/sem.fastrtps_*`가 남을 수 있으며 `scene_ab.sh`는 살아 있는 프로세스가 해당 매핑을 쓰지 않을 때만 제거한다. 공유 환경에서는 사용 여부를 추가 확인한다. `--record`는 끄는 것이 안전하며 위 예시는 사용하지 않는다.
