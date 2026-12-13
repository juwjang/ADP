# 오픈소스 출처와 구현 구분

2026-11-25 GitHub API로 실제 소스와 라이선스를 확인했다. 아래 hash는 검토한 commit이다.

|저장소|commit|라이선스|사용 범위|
|---|---|---|---|
|https://github.com/f1tenth/f1tenth_planning|70f0b6ccd09a975ee8711e132e75800da6cc61e0|MIT, Hongrui Zheng / Johannes Betz|sample → generate → weighted cost → argmin 구조를 설계 참고. 실행 코드 복사 없음|
|https://github.com/pboon09/carver_f1tenth|d59a8da0eb855be7589752387fb9c065dafea799|루트/해당 controller 라이선스 미확인. package.xml은 `TODO: License declaration`|설계 원리만 참고. 코드/PP 복사·배포 없음|
|https://github.com/AtsushiSakai/PythonRobotics|ef64608ceb0012f2a0b3d532fddc80243e807cfa|MIT, Atsushi Sakai and contributors|Frenet 후보별 제약 검사와 최저 비용 선택 원리 참고. 실행 코드 복사 없음|

원문 라이선스는 `licenses/`에 보관한다. 라이선스가 다른 firmware의 CMSIS/FreeRTOS 또는 Gym 패키지가 존재한다고 carver controller의 재사용 권한이 생기는 것으로 해석하지 않았다.

## 주요 검토 내용

f1tenth `planning/lattice_planner/lattice_planner.py`는 사용자 지정 sampling/cost/selection 함수를 등록하고 목표 pose 격자에서 G1 Hermite clothoid를 생성한다. 가중합과 argmin으로 선택한 뒤 PP tracker를 호출한다. 검토 commit의 예제는 `eval()` 호출 시 필수 cost_weights 누락, 빈 lh_centers 인덱스 대입, 미정의 trajectory_generator/N_SHIFT/N_CULL 등의 불완전 부분이 있다. 따라서 실행 가능한 완성 ROS2 회피 패키지라고 취급하지 않았다. G1만으로 매회 곡률 연결이 보장되지 않으므로 본 구현에서는 C2 Frenet 경로를 선택했다. 해당 저장소의 PP import나 tracker를 가져오지 않았다.

carver의 `ros2_ws/src/f1tenth_controller/scripts/lattice_planner.py`는 전방 및 측면 LiDAR, Raceline offset 후보, 장애물/벽 clearance, side-lock, 복귀 확인을 조합한다. 같은 파일이 `/drive`를 발행하고 `_pure_pursuit()`까지 포함하므로 통째로 가져올 수 없다. 본 구현은 원리만 참고하고, 벽을 알려진 occupancy map으로 검사하며, 전체 시야의 비지도 센서 점을 짧게 유지하고, hard side-lock 대신 이전 경로에 대한 비용 및 공통 시작 곡률로 경로 변경을 완화한다. 안전한 이전 경로라고 가정해 검사를 생략하지 않는다.

PythonRobotics `PathPlanning/FrenetOptimalTrajectory/frenet_optimal_trajectory.py`는 longitudinal/lateral polynomial 조합, global 변환, 속도/가속도/곡률/원형 장애물 제약의 순차 필터, 최저 비용 선택을 사용한다. 여기서는 알려진 GT obstacle 배열/원형 로봇 가정과 실패 시 이전 경로를 무조건 재사용하는 예제를 쓰지 않았다.

## 직접 작성한 함수

- `Reference.__init__/frame/project/speeds`: 기존 Berlin 토픽을 periodic cubic spline으로 표현하고 선분 투영으로 s,d 추정. 종료점 중복/랩 wrapping 처리.
- `quintic`: 시작/종료 d,d′,d″ 제약의 5차 다항식. 외부 코드 복사 없이 경계 방정식으로 계산.
- `Lattice.generate`: 횡 이동 완료 거리/유지/복귀 거리 변화, 위치/방향/곡률 계산, 기계 조향/조향속도/횡가속 및 종방향 속도 envelope.
- `footprints/check`: 실제 .58×.2032m 차체를 덮는 설정 가능한 다중 원 footprint, 안전 여유와 샘플 간격 여유, 지도 EDT + 센서 KD-tree 검사. 지도 밖/unknown은 통행 불가.
- `cost/plan`: Raceline 편차, clearance, 곡률, 조향변화, 이전 경로 연속성, 시간/길이 비용. 무장애물 nominal 우선. 전부 불가면 0속도 참조, 매 tick 재계산.
- `Planner.scan`: PF timestamp 기반 센서 좌표 변환, GT TF 없이 static-map signed-distance 정합, 벽과 다른 LiDAR 점 추출/voxel/memory.
- `Planner.obstacles`: 기존 감지·추적 ObstacleArray의 Frenet 범위를 map 표면 점으로 변환. spawner 위치/크기 입력 없음.
- `Planner.plan/publish`: map WpntArray, 진단 및 RViz marker만 발행. 제어 명령 생성 없음.

## 기존 프로젝트 재사용

`original_mpc/`는 기존 `experiments/mpc_optimization/original_mpc/`의 보존 사본으로, 루트 `mpc_controller`와 동일한 제어 알고리즘이다. 신규 runner의 `--mpc-version original`로 실행하며 변경하지 않는다. `optimized_mpc/`는 과거 자동화 호환용 사본이며 랩타임 우선 비교에서 `--mpc-version optimized`로 사용하며 해당 코드도 변경하지 않는다. 이 두 경로의 소스와 기존 attribution/license를 보존했다.

`run.py`는 기존 MPC 최적화 supervisor에서 파생했다. source/config snapshot, 충돌 중단, fresh-stack 개발 재배치, scorer JSON/solver/trajectory 계측을 재사용했고, 신규 Planner 시작/중복 출력 검사/센서 노이즈/진단/GUI 옵션을 추가했다. `scan_odometry.py`는 기존 LiDAR ICP odometry를 재사용하며 laser→base lateral velocity 보정 .275→.27m만 바꿨다. `estimated_tf.py`는 기존 것을 재사용하되 PF가 이미 base pose로 보정한다는 소스를 확인하고 추가 .275m 감산을 제거했다. 이는 별도 실험 디렉터리의 변경이며 원본을 덮어쓰지 않았다.

## 장애물 3개 후속 수정

외부 코드를 추가로 가져오지 않았다. `StaticMap.clearance(precise=True)`는 가까운 점유 셀을 닫힌 사각형으로 다루고, KD-tree의 미조회 셀까지 거리 하한으로 확인한다. `Lattice.clearances`는 8개 원으로 .58×.2032m 차체를 덮고 샘플 간 실제 arc/회전 변화 여유를 더한다. 기본 안전 여유 .04m는 줄이지 않았다. `plan`은 균일 격자가 놓친 좁은 통로를 위해 센서 장애물의 좌우 경계에서 추가 후보를 만들고, 이전 경로 suffix는 매번 재검사하면서 3tick까지 재사용해 전체 재계산 부담을 줄인다.

`stopping_reference`는 EKF yaw-rate/속도 또는 이전 경로 곡률에서 얻은 현재 회전 곡률을 유지하는 0속도 참조를 만든다. 안전한 짧은 기하 prefix로 자르며 이동 속도를 부여하지 않는다. `/drive`를 발행하지 않는다. `check`는 장애물 clearance에 따라 경로별 국소 참조 속도를 줄이고 반응 거리 preview 및 가감속 envelope를 적용한다. 실제 가감속/조향 명령은 기존 MPC만 계산한다. `node.py`의 후보 마커 샘플 간소화는 표시 전용이며 실제 .04m 경로/충돌 샘플을 변경하지 않는다.

기존 최적화 MPC의 `command_period=false`는 이미 있던 옵션을 시험한 것이고 MPC의 node/core/speed_safety 소스는 수정하지 않았다. 설정 차이가 있는 Run의 랩타임을 단순 동등 조건 비교로 취급하지 않는다.


후속 좌표계/계산 시간 수정도 자체 구현이다. `Planner.scan`은 지도 정합을 벽 분류에만 쓰고 장애물 좌표는 원래 PF 차량 좌표 변환을 유지한다. 최신 전체 LiDAR 점은 벽/장애물 분류와 무관하게 별도 hard collision tree로 검사한다. `footprint_radii`는 샘플 간 이동/회전 여유를 계산하며, `check`의 빠른 거부는 일부 샘플에서 이미 충돌이 증명된 후보만 제거한다. 통과 후보의 정밀 전체 검사는 생략하지 않는다. `tracker_support_m`은 측정되지 않은 tracker 박스의 임의 확장을 제한한다. `stage3_measured`/`stage3_dense`에서 sensor memory .3s와 5cm 지원 범위를 별도 시험했으며 이전 설정의 성공 결과로 대체하지 않는다.

`stable_clock.py`와 `launch/clocked_base.launch.py`는 WSL wall-clock 불연속에 대응하는 외부 실험 시계/launch wrapper이다. 단조 시계의 1배속 `/clock`을 발행하고 공개 `use_sim_time` 파라미터를 일치시킨다. simulator/race_manager 내부 또는 물리 연산/랩타임 계산을 수정하지 않았다. `run.py`는 실행 전 clock 파라미터와 단일 publisher/GT 구독 그래프를 기록한다.
