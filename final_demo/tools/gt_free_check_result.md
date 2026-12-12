# GT 구독 검사 결과 (12/12, 양철명)

주행 중인 노드가 Ground Truth(GT) 토픽을 구독하지 않는지 `gt_free_check.sh`로 확인한 결과다.

## 조건

| 항목 | 값 |
|---|---|
| 날짜 | 2026-12-12 14:51~14:55 KST |
| 컨테이너 | 깨끗한 `misys:forza_full`에서 새로 만든 컨테이너(WSL2 Docker, GPU 없음, 12코어, 메모리 7 GB) |
| 설치 | `final_demo/README.md` 2절: `git clone` 뒤 `bash install_final_demo.sh`(설치 코드 `ADP_COMMIT` = `cf3782a`, 저장소 `main` = `23429bb`) |
| 패치 | race_stack 패치 01~07이 모두 적용된 상태(역방향 `patch --dry-run`으로 확인) |
| 배포 파일 | 교수님 배포 파일 `final_setting.tar.gz`는 적용하지 않았다(이 PC에 파일이 없음). 이 파일은 `sim.yaml`과 race manager만 바꾸므로 주행 노드의 구독에는 영향이 없다 |
| 주행 | `bash /home/misys/run_final_demo.sh 1`(Berlin, 장애물 1개, seed 무작위), 화면 없이 실행 |

## 1. 구독 검사

검사한 주행 노드 13개(`ros2 node list`에서 시뮬레이터 `/bridge`, race manager `/obstacle_spawner`·`/scorer`, 내부 TF 리스너만 뺐다):

`/mppi_racer /detect /tracking /particle_filter /ekf_filter_node /speed_estimator /frenet_odom_republisher /speed_scaler /global_republisher /global_parameters /map_server /lifecycle_manager_localization /ego_robot_state_publisher`

```bash
bash gt_free_check.sh /mppi_racer /detect /tracking /particle_filter /ekf_filter_node /speed_estimator \
  /frenet_odom_republisher /speed_scaler /global_republisher /global_parameters /map_server \
  /lifecycle_manager_localization /ego_robot_state_publisher
```

결과: **종료 코드 0, 13개 노드 모두 PASS**(FAIL 줄 없음).

GT 토픽을 누가 구독하는지(`ros2 topic info -v`):

| 토픽 | 내는 노드 | 구독하는 노드 |
|---|---|---|
| `/car_state/odom_GT` | bridge | **scorer만**(채점) |
| `/car_state/pose_GT` | bridge | 없음 |
| `/sim/obstacles` | obstacle_spawner | bridge만(시뮬에 장애물 배치) |

## 2. 스크립트가 못 잡는 부분: 직접 확인

토픽 구독만으로는 TF를 어디서 읽는지와 이름이 바뀐 GT를 알 수 없다. 그래서 아래를 따로 확인했다.

**MPPI가 받는 위치·속도의 출처:** `/car_state/pose`와 `/car_state/odom`은 이름은 `car_state`지만 시뮬 브리지가 아니라 `frenet_odom_republisher`가 낸다. 이 노드의 입력은 PF 위치(`/pf/viz/inferred_pose`)와 EKF 출력(`/early_fusion/odom`)이다.

| 토픽 | 내는 노드 | 구독하는 노드 |
|---|---|---|
| `/scan` | bridge(라이다 센서) | particle_filter, detect, tracking |
| `/pf/viz/inferred_pose` | particle_filter | speed_estimator, frenet_odom_republisher |
| `/early_fusion/odom` | ekf_filter_node | particle_filter, detect, frenet_odom_republisher |
| `/car_state/pose`, `/car_state/odom` | frenet_odom_republisher | mppi_racer(`/car_state/odom`은 tracking도) |
| `/perception/obstacles` | tracking | mppi_racer |
| `/drive` | mppi_racer | bridge, speed_estimator |
| `/vesc/sensors/imu/raw` | bridge(IMU 센서) | ekf_filter_node, mppi_racer |

**EKF 속도 입력:** `ros2 param get /ekf_filter_node odom0`의 값은 `/estimated_speed/odom`이다(GT 속도 `/car_state/odom_GT`가 아님). `speed_estimator`는 `/drive` 명령과 PF 위치만 구독한다.

**detect의 TF 출처:**
- `detect`의 파라미터는 다음과 같다.

  | 파라미터 | 값 |
  |---|---|
  | `tf_source` | `pf` |
  | `pf_frame` | `laser` |
  | `max_tf_age` | 0.1 |
  | `pf_lead_s` | 0.04 |
  | `odom_topic` | `/early_fusion/odom` |

- `/tf`에서 `map`이 부모인 변환은 두 개다.
  - `map → laser`: particle_filter가 낸다.
  - `map → car_state/base_link`: bridge가 내는 GT다.
- detect는 `pf_frame`인 `laser`, 즉 PF 쪽 변환을 쓴다. GT 쪽 `car_state/...` 프레임은 쓰지 않는다. 코드는 패치 `01_detect_pf_tf.diff`다.

**PF 설정:** `localize.yaml`의 값은 `max_particles: 3000`, `odom_catchup: 1`이다.

**출발 위치 지정(`init_pose.py`):** `/bridge` 파라미터에서 출발 위치(0.500, 1.250, −0.700)를 읽어 `/initialpose`를 보냈다. PF 출력만으로 수렴을 확인했고, 첫 시도에 성공했다(오차 0.012 m, 0.001 rad).

## 3. 이 판의 주행 결과(참고)

GT 검사를 위해 돌린 판이라 성능 측정용은 아니다. GPU가 없는 노트북이라 평가 PC보다 느리다.

| 항목 | 값 |
|---|---|
| 완주 랩 | 10랩, 충돌 0 (랩 10.38~12.31 s, 최고 10.38 s) |
| 그 뒤 | 다음 랩 약 6초에 벽 충돌 1번(`(-1.19, -3.17)`) |
| PF 로그 | EKF 끊김 0.55~0.71 s를 "gap: dropping"으로 4번 처리했다. 그중 3번은 충돌 뒤 차가 멈춰 있을 때다. 이동량 0.95 m 점프는 스캔 1개라 `odom_catchup`이 적용되지 않고 버렸다 |

- 0.5초 넘는 끊김은 `odom_catchup` 설계의 범위 밖이다(`race_stack_changes/pf_catchup/pf_catchup_design.md` "비목표"). 이 PC에서 EKF 끊김이 평소보다 길게 나온 것으로 보인다.
- 충돌과 PF 끊김의 관계는 이 한 판으로 확인하지 못했다.
