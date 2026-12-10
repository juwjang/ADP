# race_stack_changes: 측위(PF)와 Perception의 GT 제거

담당: **양철명 (측위·PF 담당)**

이 폴더는 수업 기본 race stack(`misys:forza_full`)에서 측위와 Perception이 주행 중 Ground Truth(GT)를 쓰지 않도록 바꾼 변경을 diff로 모은 것이다. diff는 `race_stack` 루트 기준(`patch -p1`)이고, 수업 제공 원본 파일 전체는 올리지 않는다.

## 담당과 출처

| 항목 | 내용 | 담당 |
|---|---|---|
| PF 수렴 시간·위치 오차 측정 | `pf-measurment` 브랜치 `20738b5`(12/4), `pf/pf_evaluation/` | 양철명 |
| diff 01~05 | 12/1(GT 제거)·12/5(PF 끊김 대책)에 시뮬 컨테이너에 적용된 변경을 원본과 비교해 뽑은 것 | 원작성 장주원, 정리·검증 양철명 |
| `pf_catchup/` | PF 끊김 대책(`odom_catchup`)의 판정 시험·비교 기준·설계 기록 | 원작성 장주원, 정리·검증 양철명 |

같은 diff가 제출 패키지 `final_demo/race_stack_changes/`에도 들어 있다. 설치 스크립트는 그쪽을 적용한다.

## 왜 필요한가

평가 공지는 주행 중 GT 사용(자차 포즈, 장애물 위치·크기 등)을 감점한다. 기본 스택을 조사해 보니 자차 위치는 PF였지만, 두 곳에 GT가 섞여 있었다.

- **장애물 검출:** 시뮬 브리지가 실제 상태로 `map → car_state/base_link` TF를 냈다. detect 노드는 이 TF로 스캔을 map 좌표로 옮겼다. 그래서 장애물 좌표가 GT 자차 위치로 계산됐다.
- **속도:** EKF 입력이 `/car_state/odom_GT`(시뮬 정답 속도)였다. 이 속도가 MPPI 상태와 PF 모션 업데이트에 들어갔다.

## diff별 설명

| 파일 | 바꾼 곳 | 내용 |
|---|---|---|
| `01_detect_pf_tf.diff` | `perception_cpp/src/detect.cpp` | 스캔을 map으로 옮길 때 GT TF 대신 PF TF를 쓴다 |
| `02_state_estimation_gt_free.diff` | `state_estimation/` (launch, 설정, 새 노드 `speed_estimator.py`) | EKF 속도 입력을 GT에서 추정 속도로 바꾼다 |
| `03_particle_filter_odom.diff` | `particle_filter/particle_filter.py`, `config/localize.yaml` | PF 이동량 처리: 끊김·점프 보호와 `odom_catchup` |
| `04_tracking_lap_memory.diff` | `perception/tracking.py`, `perception_cpp/src/tracking.cpp` | 랩이 바뀌면 이전 랩의 정적 장애물 추적을 지운다 |
| `05_frenet_pose_lead.diff` | `frenet_odom_republisher_node.py` | PF 위치를 EKF 속도로 0.04초 앞으로 외삽한다 |

### 01 detect: PF TF 사용
- 새 파라미터:
  - `tf_source`: 기본 `pf`. `scan`이면 예전 방식이다.
  - `pf_frame`: `laser`.
  - `laser_offset_x`: 0.27 m. PF 프레임에서 라이다까지 거리다.
  - `max_tf_age`: 0.10 s. 이보다 오래된 PF TF면 그 스캔은 버린다.
  - `pf_lead_s`: 0.04 s.
  - `odom_topic`: `/early_fusion/odom`.
- PF는 스캔보다 약 0.04초 늦다. PF 위치를 GT와 시간 이동해 맞춰 본 최적 이동이 이 값이다. 그래서 EKF 속도·각속도로 0.04초 앞으로 외삽한 위치로 스캔을 옮긴다.
- 대가: 장애물 좌표에 PF 오차가 들어간다. 대신 주행 중 GT를 쓰지 않는다.

### 02 EKF 속도 입력 교체
- 새 노드 `speed_estimator`는 `/drive` 명령 속도를 1차 지연 모델로 굴려 속도를 추정한다.
  - 모델 값: 시정수 0.12 s, 가속 한계 8 m/s², 감속 한계 10 m/s², 이득 0.97.
  - PF 위치 변화로 천천히 보정한다(`pf_gain` 3.0/s, 창 0.20 s). 오래된 PF나 큰 점프는 무시한다.
  - 출력 토픽은 `/estimated_speed/odom`이다.
- 새 설정 `ekf_gt_free.yaml`은 `odom0: /estimated_speed/odom`이고, `ekf_launch.py`가 이 파일을 쓴다.
- 계수는 실제 주행 기록에서 GT와 비교해 맞췄다. 속도 오차 RMS는 0.38에서 0.064 m/s로 줄었다(검증 6판 0.067~0.074).
- EKF와 speed_estimator는 `use_sim_time`을 끈다. 시뮬이 `/clock`을 내지 않아서, 켜면 EKF가 멈추고 PF 초기화가 실패한다.

### 03 PF 이동량 처리와 `odom_catchup`
- **11/17 보호:** EKF 출력이 0.5초 넘게 끊기거나, 한 메시지에 0.6 m 넘게 뛰면 그 이동을 버린다. 시뮬까지 함께 멈춘 경우를 막기 위한 장치다. 이때 차는 서 있는데 EKF는 속도 × 시간으로 1.2~1.8 m를 알려 준다.
- **문제(12/5):** EKF만 약 0.35초 끊긴 뒤, 그동안의 이동이 메시지 하나에 몰려 왔다. 보호 장치가 이 진짜 이동까지 버려서 PF가 1.5~2.3 m 뒤처졌고, 차가 벽에 부딪혔다.
- **두 경우를 구분하는 기준:** 끊긴 동안 들어온 스캔 수다.
  - EKF만 끊긴 경우에는 시뮬이 돌고 있으므로 스캔이 계속 들어온다(실측 36개).
  - 시뮬도 멈춘 경우에는 스캔이 2~3개뿐이다.
- **수정 내용:**
  - 끊긴 동안 스캔이 10개 이상이면, 그 뒤 메시지 3개 안의 큰 이동을 적용한다.
  - 그 한 번만 입자 잡음을 키운다(이동의 10%, 0.15 rad).
  - `localize.yaml`의 `odom_catchup: 1`로 켠다. 0이면 예전 코드와 완전히 같게 동작한다.
- **결과:**
  - 기록 재생 결과: EKF만 끊긴 5판(판마다 씨앗 3개)에서 0.2초 뒤 오차가 1.29~2.42 m에서 0.07~0.30 m로 줄었다.
  - 시뮬에서 EKF를 일부러 0.35초 멈춘 시험: 기존 PF는 첫 랩에 벽에 충돌했다. 수정본은 멈춤 9번을 모두 버티고 4판 40랩을 무충돌로 달렸다.
  - 자세한 내용은 `pf_catchup/pf_catchup_design.md`에 있다.

### 04 tracking: 랩마다 정적 장애물 기억 지우기
장애물은 랩마다 새로 놓인다. 그래서 이전 랩에서 본 정적 장애물이 남아 있으면 없는 장애물을 피하게 된다. 랩이 바뀌면 파이썬·C++ tracking 모두에서 정적 추적을 지운다.

### 05 frenet: PF 위치 앞당기기
PF가 한 갱신만큼 늦으므로, `pose_lead_s`(0.04 s)만큼 EKF 속도로 외삽한 위치를 frenet 좌표로 낸다. 최종 패키지는 파이썬판 `frenet_odom_republisher_node`를 직접 띄우므로 이 diff는 파이썬판에 적용된다. 원본 forza_full launch는 C++판을 띄운다.

## pf_catchup/ 시험

| 파일 | 내용 |
|---|---|
| `pfc1_test.py` | `odom_catchup` 판정 시험 6개. 실제 PF 노드·지도·레이 마칭을 쓰고, 시뮬은 쓰지 않는다 |
| `pf_before_catchup.py` | 비교 기준: 원본 PF + 11/17 보호, `odom_catchup` 없음 |
| `pf_catchup_design.md` | 설계, 기록 재생·시뮬 시험 결과, 남은 위험 |

판정 시험 6개:
- T0: 끔 동치(입자·가중치·추정 자세 완전 일치).
- T1: EKF만 끊김(켬이면 적용하고 오차가 작다).
- T2: 시뮬도 멈춤(켬이어도 버린다).
- T3: 창 만료.
- T4: 말이 안 되는 점프는 버린다.
- T5: 평소 주행에서는 켬과 끔이 같다.

ROS 환경(`rclpy`, `range_libc`)이 있는 `misys:forza_full` 컨테이너에서 돌린다.

```bash
cd ~/forza_ws/race_stack
D=<이 폴더 경로>
cp $D/pf_catchup/pf_before_catchup.py /tmp/pf_before.py
for p in $D/0*.diff; do patch -p1 < $p; done
cp particle_filter/particle_filter/particle_filter.py /tmp/pf_after.py
colcon build --packages-select perception perception_cpp state_estimation particle_filter frenet_odom_republisher --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 $D/pf_catchup/pfc1_test.py /tmp/pf_before.py /tmp/pf_after.py   # 6개 통과
```

## 확인한 것

- 12/11: 이 폴더의 diff 01~05가 제출 패키지 `final_demo/race_stack_changes/` 01~05와 내용이 같음을 확인했다(줄바꿈 차이만 있음).
- 주행 중 GT 구독이 없는지는 `final_demo/tools/gt_free_check.sh`로 확인한다. 결과는 그 커밋에 따로 남긴다.
