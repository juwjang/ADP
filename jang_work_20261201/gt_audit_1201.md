# GT 의존성 정적 조사 (2026-12-01)

컨테이너(`crazy_shamir`, `misys:forza_full` 기반)의 설치된 설정과 코드를 읽기만 했다. 시뮬은 돌리지 않았다. 경로는 `/home/misys/forza_ws/race_stack/` 기준이다. 줄 번호는 이번에 읽은 파일 기준이다.

**결론 요약**: 주행 중 쓰는 입력 세 갈래 중 **두 갈래에 GT(시뮬 정답 값)가 섞여 있다.** 자차 위치 입력은 PF라서 괜찮지만, (1) 속도 입력(EKF)이 GT 속도를 받고, (2) 장애물 검출(Perception)이 GT 위치 변환(TF)을 쓴다. 평가 공지의 "주행 중 GT 사용 시 감점"에 해당할 수 있다. 다만 이 경로들은 수업이 배포한 기본 스택의 구조이고, 평가장에서 어떤 센서 토픽에 노이즈를 넣는지는 모른다(조교 확인 필요).

## 1. 주행 입력 세 갈래

| 입력 | 우리 노드가 읽는 것 | 실제 출처 | GT 여부 |
|---|---|---|---|
| 자차 위치 | `/car_state/pose` | `frenet_odom_republisher`가 `pose_source=pf`일 때 `/pf/viz/inferred_pose`(PF 추정)를 재발행 | **PF 기반(GT 아님)** |
| 자차 속도 | `/car_state/odom`의 Twist | 같은 노드가 Pose는 PF, Twist는 `/early_fusion/odom`(EKF)에서 가져와 합침 | **EKF가 GT 속도를 입력으로 받음 (아래 2번)** |
| 장애물 | `/perception/obstacles`, `/perception/detection/raw_obstacles` | `detect`가 스캔을 map 프레임으로 바꿔서 검출 | **GT TF를 사용 (아래 3번)** |

근거: `utilities/nodes/frenet_odom_republisher/launch/frenet_odom_republisher_launch.xml`(pose_topic 선택, 5행), `.../frenet_odom_republisher_node.py`(발행 40~42행, 구독 57~58행, 주석 108·114행 "Pose=PF, Twist=EKF").

## 2. 속도: EKF 입력이 GT 속도

- `state_estimation/launch/ekf_launch.py`는 `config/ekf_sim.yaml`을 쓰고 출력을 `/early_fusion/odom`으로 보낸다.
- `config/ekf_sim.yaml` 30행 `odom0: /car_state/odom_GT`, `odom0_config`는 vx, vy만 사용(true). 즉 **시뮬의 정답 속도**가 EKF에 들어간다. 같은 파일의 `imu0: /vesc/sensors/imu/raw`(48행)는 `gym_bridge.py`가 시뮬 상태에서 만든 값(각속도 z 등, 407~433행)이고 노이즈 처리는 보이지 않는다.
- 실차용 `config/ekf.yaml`은 80행에서 `odom0: /car_state/odom_GT`를 주석 처리해 두었다. 즉 GT 사용은 sim 설정 전용이다.
- 결과로 우리 속도 입력과 PF의 모션 업데이트(`/early_fusion/odom`)가 GT 속도에 영향을 받는다.

## 3. 장애물: 검출이 GT TF를 쓴다

- `base_system/.../gym_bridge.py` 554~559행은 **시뮬의 실제 상태**로 `map → car_state/base_link` TF를 발행한다. 스캔의 frame_id는 `car_state/laser`(373행)다.
- `perception_cpp/src/detect.cpp` 229~231행은 `lookupTransform("map", scan_->header.frame_id)`로 스캔을 map으로 바꾼다. 파이썬 `perception/perception/detect.py` 660행도 같다. 이 TF가 GT 기반이라 **장애물의 map 좌표가 GT 자차 위치로 계산**된다. 실패하면 최신 TF를 쓰는 대체 경로가 있다(244~246행).
- PF는 별도로 `map → laser` TF를 발행한다(`particle_filter.py` 247~267행, frame 이름이 `laser`). 프레임 이름이 달라 `detect`가 이걸 쓰지 않는다.

## 4. 해결 방향 (우선순위와 위험)

1. **Perception TF를 PF 기반으로 바꾸기** (가장 직접적, 정성 평가의 "Perception 개선"과도 맞음)
   - `detect`의 프레임 조회를 PF의 `map → laser`로 바꾸거나 파라미터로 선택하게 한다(수 줄 규모).
   - 위험: 장애물 좌표에 PF 오차와 시각 정렬 오차가 들어간다. 지금까지의 시험 결과는 GT 품질 좌표 기준이라, 바꾼 뒤 통과율이 **떨어질 수 있다.** 반드시 시뮬에서 다시 측정해야 한다.
2. **EKF 속도 입력 교체**: GT 속도 대신 쓸 수 있는 신호(IMU 가속 적분, PF 위치 미분, 명령 속도 등)를 EKF에 연결한다. 평가장이 노이즈를 넣는 토픽이 무엇인지에 따라 달라진다.
3. **노이즈 내성 시험을 먼저 해 두기**: 평가에서 센서 노이즈가 들어가므로, 속도와 위치에 가우시안 노이즈를 넣은 상태에서 통과율이 얼마나 떨어지는지 시험한다. 노이즈 크기는 비공개라 여러 수준으로 본다.

## 5. 조교에게 확인할 것 (사용자 확인 필요)

- 평가에서 노이즈를 넣는 센서 토픽 이름은 무엇인가? `odom_GT`와 `/vesc/sensors/imu/raw`가 포함되는가?
- 기본 스택의 EKF가 `odom_GT`를 입력으로 쓰는 구조는 "GT 사용" 감점에 해당하지 않는가? 감점 대상은 우리가 추가한 코드인가, 스택 전체 경로인가?
- 장애물 검출의 GT TF 사용은 감점 대상인가? (`detect`가 시뮬 TF를 쓰는 것은 배포 기본값이다)

## 6. 한계

- 위 내용은 설치된 파일을 읽은 정적 분석이다. 실제 실행 중 그래프(어떤 노드가 어떤 TF를 쓰는지)와 평가장 설정은 확인하지 못했다.
- 감점 해당 여부는 평가자의 판단이라 단정할 수 없다.
