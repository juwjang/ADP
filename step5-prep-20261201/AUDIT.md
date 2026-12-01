# Berlin 사전 검증 감사 · 2026-12-01

**판정은 기하·설정·복원 결과 PASS, 실제 주행 BLOCKED다.** 감사에서는 보존 파일을 대조하고 미달 배치의 후보를 검사했다. 시뮬레이터, 컨트롤러, 전체 시험 및 성능 벤치는 기동하지 않았다. 현재 결선은 P1 A `f4b4e45` / B `1648c8b`, P2 A `80ad37c` / B `3325577`이다. B 최종 운영 커밋은 미정이다. [전체 해시와 최초 실험 기록](REPORT.md) · [담당자 전달문](HANDOFF.md)

## 1. 증거 감사

| 대조 대상 | 실제 확인한 내용 |
|---|---|
| 원본 및 보존성 | `evidence.sha256` 23/23 일치. Windows 다운로드 폴더의 지도 4개가 shared 사본과 바이트 동일. 저장소는 외부 경로와 지문만으로 입력을 식별한다. 수업 최종 배포본과 동일한지와 재배포 권한은 미확인이다. |
| 기하 | 최초와 `reproduction1/geometry`의 queries·각 C++ 출력·결과 JSON이 동일. 저장소 요약도 일치. 두 버전 각각 26개 비교 필드에서 실패 0. 유효 488점, 길이 48.783921070650806 m, 투영 1,955점, PP 91상태. 유일한 비영 오차는 곡률 abs 5.551115123125783e−17, rel 2.4443482788515146e−16. 두 495,657 B 출력의 SHA-256 동일. 이는 발행 명령이나 폐루프 성적에 대한 검증 범위를 포함하지 않는다. |
| 설정·skip | 서비스 JSON 5개에 대해 parameters.csv의 키별 ROS 타입·적용값·미선언 표기를 대조. Phase 1 129개, Phase 2 135개. 양 실행 디렉터리의 JSON 및 세 YAML 일치. 보존 pytest 로그는 실제 Berlin hairpin 1 PASS, 외부 merge 원본 부재 1 SKIP. |
| 배치·매트릭스 | 저장소의 완성된 120행 배치표가 보존 출력과 재현 출력 모두와 동일. `placements.csv`(2,253 B)는 최초 중단본이다. matrix 216행에서 군당 72행, 각 조건의 3반복에 군별 순서 1·2·3이 한 번씩 나타남을 확인. |
| 재현 명령 | `recheck.sh`가 설치된 reader, 커밋별 A 정적 라이브러리, Python A2, strict.py, 실제 고정 ROS 노드와 직접 연결됨을 스크립트·colcon 기록·재현 출력으로 확인. step5 바이너리들은 Step 4/5의 외부 install·map-view·원본 gaps 로그를 필요로 한다. `ADP_P2_INSTALL`을 다른 값으로 설정하면 대상이 달라지므로 이 감사 기준 재현 시 해제한다. 최초 빌드·map-view는 이미 존재한다. `prepare_view.sh`는 기존 뷰 위에서 다시 실행할 수 없다. |
| 미실행 경계 | no-input 기록의 `reason=setup_error`, `launch_ns=null`. 주행 감독 도구의 양성 경로·PF 수렴·점수·메모리·실제 발행률은 미검증. smoke CSV는 파서 점검에 쓰였다. |

WSL 원본은 `/mnt/c/Users/leejuwhan/Downloads/berlin-map/berlin`, 보존 루트는 `/home/leejuwhan/shared_dir/adp-step5-prep-20261201`이다. 아래 명령은 기존 컨테이너의 misys 셸에서 읽기 전용으로 확인할 수 있다. [선택 증거](evidence.sha256) · [기하 결과](geometry-results.json) · [재현 스크립트](recheck.sh)

```bash
K=/home/misys/ADP/step5-prep-20261201
D=/home/misys/shared_dir/adp-step5-prep-20261201
S=/home/misys/forza_ws/race_stack
(cd "$D" && sha256sum -c "$K/evidence.sha256")
(cd /tmp/adp-gaps-Bp8axN && sha256sum -c "$K/gaps/raw.sha256")
(cd "$S" && sha256sum -c "$K/audit-sources.sha256")
cmp "$D/geometry/cpp1.json" "$D/geometry/cpp2.json"
cmp "$K/configs/placement-schedule.csv" "$D/reproduction1/placement-schedule.csv"
cmp "$K/gaps/summary.csv" "$D/reproduction1/gaps/summary.csv"
```

### 과거 성능 수치의 분모

원본 `plain.cpp`, `split.cpp`, `run.sh`의 측정 경계, 선행 `summarize.py`의 quantile 공식, 원시 36개 파일 지문을 대조했다. 24개 trial에서 `warmup=0`인 행을 직접 골라 **132행 전체의 평균·p50·p95·p99·max, 초과 수·비율·최장 연속 길이**를 별도로 재계산했다. CSV의 소수 여섯 자리 기록 정밀도에서 일치했다.

- 2반복 × 장애물 0·3·5 × base/new = 모드당 12 trial. 첫 100콜백을 빼고 plain은 각 1,000, split은 각 400콜백이다. 합계는 steady 12,000 + 4,800콜백이다. split의 step과 9개 span이 같은 콜백을 공유한다.
- steady-clock ns / 1,000,000 = ms. p99는 정렬된 표본의 1-based `ceil(0.99n)`번째 값. `>25,000,000 ns`만 초과로 세고 분모는 그 trial의 steady 콜백 수다. span 값은 콜백당 누적치다. 한 콜백 안에서 호출된 횟수로 다시 나누지 않는다.
- 예를 들어 장애물 5개에서 plain의 초과는 반복 1이 614→22/1,000, 반복 2가 672→9/1,000이다. 각각 p99 31.268→29.208 ms, 32.408→24.631 ms로 보고서의 반올림값과 일치한다.
- 기존 A 인수인계 17절의 p99 14.593 ms와 24.445 ms는 고정 noise·그룹 replay, 30×3=90회의 기록이다. 후자의 0/90·24.445 ms는 해당 표의 수치와 일치한다. 그 문서에는 gaps 실험의 반복별 수치가 없으며 옛 summary.csv 원본도 없어 **옛 요약과의 행별 일치 및 서식은 확인 불가**다. [복원 CSV](gaps/summary.csv) · [A 인수인계 17절](../c++1/HANDOVER_CURRENT.md#part-17)

## 2. GT가 제어로 들어가는 경로

아래는 `base_system_launch.xml`의 sim/PF 분기와 Step 5 C++ 결선에서 **설정으로 확인한 경로**다. 현재 실행 중인 그래프와 구분했다. 컨테이너에서 `ROS_LOCALHOST_ONLY=1`로 domain 0·37·73 각각에 `ros2 topic list -t --no-daemon --spin-time 1`을 수행했으며 관찰된 것은 `/rosout`, `/parameter_events`뿐이었다. 두 설치 overlay의 launch/XML/Python/YAML에서 별도 noisy odom/IMU 입력 설정도 찾지 못했다. 평가장이나 다른 domain에 센서 공급자가 있는지는 미확인이다. [사용한 소스·설정의 SHA-256](audit-sources.sha256)

```mermaid
flowchart TD
  G["Gym bridge · 실제 차량 상태"] -->|"/car_state/odom_GT · vx, vy"| E["robot_localization EKF"]
  G -->|"/vesc/sensors/imu/raw · yaw, wz"| E
  E -->|"/early_fusion/odom · pose 증분"| P["Particle filter"]
  G -->|"/scan"| P
  MAP["map_server"] -->|"/map_server/map"| P
  P -->|"/pf/viz/inferred_pose"| F["Frenet odom republisher"]
  E -->|"/early_fusion/odom · twist"| F
  F -->|"/car_state/pose · x, y, yaw"| M["C++ ControlCore → MPPI → /drive"]
  F -->|"/car_state/odom · vx"| M
  G -->|"실제 map → car_state/base_link → car_state/laser"| T["TF lookup · map ← scan frame"]
  G -->|"/scan"| D["perception_cpp/detect"]
  T --> D
  F -->|"/car_state/frenet/odom"| D
  D -->|"/perception/detection/raw_obstacles"| M
  D -->|"/perception/detection/raw_obstacles"| R["perception/tracking"]
  F -->|"/car_state/odom 및 frenet/odom"| R
  R -->|"/perception/obstacles"| M
  G -->|"/car_state/odom_GT 및 /sim/collision"| S["scorer · 채점"]
  S -->|"/sim/lap_count"| O["spawner · 환경 배치"]
```

| 경계 | 설치 소스 및 실제 사용 값 |
|---|---|
| Gym publisher | `stack_master/config/SIM/sim.yaml:28–37`, `gym_bridge_launch.py`, `gym_bridge.py:163–170,213–230,402–451,486–522`. bridge가 `car_state`와 `odom_GT`를 조합해 Odometry를, 같은 시각에 pose_GT와 Imu도 발행하도록 구성된다. 현재 활성 데이터 publisher는 관찰되지 않았다. |
| odom_GT 구독자 | 이 평가 launch의 기본 구독자는 `/ekf_filter_node`와 `/scorer`다. 선택 진단 `race_manager/diagnose.py:50`도 이 토픽을 읽는다. 진단은 기본 주행 절차에 없다. PF·republisher·MPPI의 odom 입력 이름은 각각 아래와 같다. |
| EKF 입력·출력 | `frenet_odom_republisher_launch.xml:7–18 → state_estimation/launch/ekf_launch.py → ekf_sim.yaml:69–95,163–179`. 2D, 50 Hz, control 입력 off. odom0에서 vx·vy만, imu0에서 **yaw와 각속도 z**를 선택한다. 주석과 일부 값이 달라 실제 bool 마스크를 따랐다. imu relative=true. 데이터 출력은 `/odometry/filtered` remap → `/early_fusion/odom`(Odometry). world/odom=`odom`, base=`car_state/base_link`, publish_tf=false, publish_acceleration=false, diagnostics 켜짐. |
| PF 입력·출력 | `particle_filter/config/localize.yaml:4–5`, `particle_filter.py:151–198,243–294,355–383,709–729`. `/scan`, 지도 서비스, filtered odometry를 소비한다. `odomCB`는 EKF **pose**의 연속 x/y/heading 증분을 차체축으로 바꿔 motion update에 쓰고 vx도 보관한다. 초기화·진단 입력은 /initialpose, /clicked_point, /joy다. 출력은 `/pf/viz/inferred_pose`, `/pf/pose/odom`, 입자·fake scan 등 시각화, TF `map → laser`다. published inferred pose에 0.27 m 레이저 오프셋 보정이 있다. |
| 제어기 상태 | `frenet_odom_republisher_node.py:41–55,73–103`가 최근 PF pose와 EKF twist를 결합한다. outgoing odom의 header는 PF pose에서 가져온다. 이 시각을 원본 twist 취득 시각으로 쓸 수 없다. 고정 B `c++2/ros/adp_mppi_racer/src/node.cpp:54–58`은 pose의 x·y와 quaternion yaw, odom의 linear.x만 읽는다. `ControlCore::control`은 v를 0 이상으로 제한하고 steering observer와 선택적 지연 보상을 적용한다. **측정 yaw rate를 직접 넘기는 구독은 없다.** IMU yaw rate는 EKF→PF를 거쳐 자세에 영향을 준다. A의 ST rollout은 초기 yaw rate가 생략되면 `v*tan(steer0)/(lf+lr)`로 시작한다. |
| 인식의 별도 GT 경로 | `gym_bridge.py:373,403–404,543–559,611–620`에서 scan frame은 `car_state/laser`, Gym 실제 위치·yaw로 `map → car_state/base_link`, 고정 외부 보정으로 `base_link → laser`(양쪽 모두 car_state namespace)를 발행한다. `perception_cpp/src/detect.cpp:225–260,332–349`는 scan stamp의 map←scan TF, 실패 시 최신 TF를 조회해 검출 좌표를 변환한다. 둘 다 실패해도 identity 초기값으로 후속 코드가 진행하므로 TF 누락만으로 정상 판정할 수 없다. PF가 발행하는 `laser`와 scan의 `car_state/laser`는 서로 다른 frame이다. raw→B raw confirm 및 raw→tracking→B 두 갈래에 영향을 준다. tracking은 scan·전역 경로·차량 Frenet/Cartesian odom도 읽는다. |
| 채점·환경·기록 | scorer의 odom_GT는 랩·접촉 기록용이다. /sim/lap_count가 spawner를 통해 다음 환경 배치를 바꾸지만 그 정보가 MPPI의 pose 또는 장애물 정답 입력으로 직접 전달되지는 않는다. Gym은 `/sim/obstacles`로 환경과 스캔을 생성한다. EV2의 PF/GT 비교는 출발 전 초기화 프로세스, EV1_posecmp는 선택적 진단이다. Step 5 감독 스크립트는 PF 초기화 종료 후 제어기를 시작한다. |

C++ detect는 설치된 ELF를 사용한다. 설치 ELF에서 두 단계 TF 조회의 경고 문자열을 확인했고 CMake cache의 소스 루트가 조사한 perception_cpp와 일치한다. 설치 ELF SHA-256은 `4d2369c4c8ec6211a38ef78c3bdc931070052f0dbfe7b8a61db1d80d53898242`다. 빌드·설치 ELF의 전체 파일 해시는 다르지만 Build ID와 readelf로 덤프한 .text 섹션은 동일했다. 가동 중 실제 TF authority·지연·대체 publisher는 이번 감사로 확정할 수 없다.

### 센서 메시지 계약과 해결 범위

| 항목 | 현재 Gym → EKF | 평가장 확인 항목 |
|---|---|---|
| odom | nav_msgs/Odometry. stamp는 bridge clock, header=map, child=car_state/base_link. twist.linear.x/y [m/s]. 6×6 twist covariance의 vx/vy 분산 0.02/0.05. pose 성분은 odom0 mask에서 빠진다. | 허용된 noisy 또는 wheel odom의 publisher·타입·QoS, twist의 **차체축**·부호·단위, child frame↔EKF base 변환, vx/vy 유효성·공분산. 횡속도가 없는 센서의 vy=0을 측정값으로 단정하면 안 된다. |
| IMU | sensor_msgs/Imu, frame=car_state/base_link, 같은 bridge stamp. quaternion은 실제 yaw, angular_velocity.z는 모사 차량의 yaw rate [rad/s], 가속도는 [m/s²]. 3×3 행렬의 diagonal은 0, off-diagonal은 1e−9로 기록된다. 이 값은 노이즈 주입이나 보정된 공분산의 증거가 아니다. | noisy IMU의 방향 추정 제공 여부·quaternion/ENU 축, wz 단위, frame↔base TF, timestamp, orientation/angular covariance의 유효성 및 미제공 표시. gyro 전용이면 yaw 융합 마스크를 재검토한다. |
| 시각·발행 | bridge의 ROS clock으로 stamp, scorer는 monotonic. 상위 launch의 use_sim_time 인자와 EKF node의 실제 parameter 전달은 다르다(ekf_launch.py의 명시적 override가 주석). | 같은 clock epoch, /clock 공급 여부, 동적 TF와 scan stamp 일치·역행·stale·빈도, per-node use_sim_time을 실제 서비스와 메시지에서 확인. steady 성능 clock을 ROS header와 직접 빼지 않는다. |

**판정.** 현재 구성에서 raw IMU 발행 코드는 확인했다. 평가용 noisy odom/IMU의 실물, 이름, 메시지 및 covariance는 확인되지 않아 호환성은 **미확인**이다. 최종 공급자가 같은 타입·축·시각·유효 채널을 제공하면 **EKF 노드에 국한한** odom0/imu0 YAML 또는 remap으로 입력을 교체할 수 있다. 기존 EKF launch는 설정 파일 경로를 고정하므로 대체 launch/overlay 또는 해당 노드 scope의 remap이 필요하다. scorer의 GT는 그대로 유지한다.

입력 데이터 계약이 다르면 상태 추정 담당자가 measurement mask·TF·시간 설정을 먼저 결정한다. TwistStamped/다른 좌표계처럼 변환이 필요한 경우에만 외부 어댑터를 검토한다. 센서 자체가 공급되지 않으면 remap으로 해결할 수 없다. 신규 EKF 구현이 필요하다는 근거는 없다. Perception은 별도로 실제 scan frame에 대해 **추정 pose와 보정된 센서 외부 변환**만 사용하도록 TF 가시성/authority를 분리해야 한다. 토픽 remap은 메시지의 frame_id를 바꾸지 않는다. Gym broadcaster 격리 시 바퀴/레이저 외부 TF까지 누락되는지, PF가 이미 적용한 레버암을 두 번 적용하는지 검증한다. 승인 전에는 Gym·race manager·운영 소스를 변경하지 않는다.

## 3. 5개 요청에서 4개가 선택된 원인

`obstacle_spawner.py`는 지도·설정으로 후보를 만든 뒤 `random.Random(seed)`에서 recipe와 shuffle 순서를 연속 소비한다. lap 0을 즉시 배치하고 lap_count가 바뀔 때마다 한 번 더 뽑는다. `placement.py:134–192`는 이미 고른 후보를 유지한 채 slot을 채우고, 마지막으로 같은 순서에서 남은 후보를 한 번 훑는다. 개수가 부족해도 반환하며 되돌아가 다른 네 개 조합을 찾지 않는다. spawner는 부족 수를 경고하고 실제 선택 목록을 발행한다.

보존된 미달 5행에는 recipe 완화 문자열이 모두 비어 있었다. 이를 확인하기 위해 설치된 함수로 Berlin 후보를 한 번 생성하고 해당 행의 네 후보 ID를 고정했다. 아래는 최종 후보 7,564개 각각에 **원본 판정 순서로 처음 탈락하는 이유**를 적용한 결과다. 이미 선택한 4개를 제외한 모든 후보가 XY 중심거리 또는 트랙 종방향 간격에서 탈락했다. 이 조건에서는 통로 폭 검사를 통과할지에 관계없이 다섯 번째 후보가 남지 않는다.

| seed | lap | 요구 종방향 간격 m | 이미 선택 | XY 탈락 | 종방향 탈락 | 남은 후보 |
|---:|---:|---:|---:|---:|---:|---:|
| 2026 | 2 | 8.497151739 | 4 | 347 | 7,213 | 0 |
| 2026 | 4 | 8.497151739 | 4 | 422 | 7,138 | 0 |
| 2030 | 1 | 8.497151739 | 4 | 415 | 7,145 | 0 |
| 2031 | 6 | 7.080959783 | 4 | 579 | 6,981 | 0 |
| 2031 | 9 | 8.497151739 | 4 | 477 | 7,083 | 0 |

재계산 기준은 `c in chosen` → 기존 중심과의 `math.dist(xy)<0.30+0.50` → `abs(track.arc_delta(old.s,c.s)) < spread*_band(pool)/(_groups(slots,5)+1)` → `_corridor(chosen+[c],track,0.15)<0.31+2*0.05` 순서다. 각 수치는 이 순서에 따른 상호 배타적 카운트다. 다른 네 후보로 시작해도 5개 배치가 불가능하다는 전역 판정은 하지 않았다. [120개 배치와 후보 순서](configs/placement-schedule.csv)

**비교 방법.** 두 기존 오프라인 실행의 배치표 SHA-256은 모두 `b0aff0f6522e1f2b67d92875acf1b8d4467f03fc8efd5fced5f577234d159618`이다. 실제 Phase 1/2의 Berlin 주행 대응은 아직 0쌍이다. 각 run의 지도 SHA·spawner 소스/설정 지문·seed·요청 수와 실제 lap 이벤트 순서를 보존한다. 같은 seed에서도 lap만 따로 reseed하거나 이벤트가 누락되면 배치가 달라질 수 있다. 각 군에서 도달한 공통 lap마다 race.log의 `lap, requested, placed, ordered candidate IDs`를 표 및 상대 군과 대조한다. 불일치·미도달·동일 lap의 재배치도 기록한다. 채점 전용으로 관찰할 경우 최초 /sim/obstacles PoseArray의 위치·방향 지문을 추가 대조할 수 있다.

현재 `run_trial.sh`가 조건과 spawner 설정, 최초 배치, race.log를 보존하고 `trial_summary.py`가 주행 시작 후 `placed_by_lap`, `short_placement_laps`를 만든다. 개수만 같아도 ID 검사는 별도로 필요하다. 첫 lap에서도 개수가 적으면 현 감독기는 컨트롤러 시작 전 중단하며, 이때 요약에는 lap별 배치 수가 없을 수 있다. 이번 5건은 모두 lap 1 이후다. 모든 시도에 대해 raw race.log에서 실제 수·ID를 살려 두고, 부족한 랩은 요청 5 / 실제 4로 표시한다. 별도 4개 조건으로 재분류하거나 결과에서 삭제하지 않는다. 같은 요청에서의 성적과 조건 충족 여부를 같이 제시하고 공식 채점 귀속은 담당자와 합의한다.

## 4. 216회 예산과 단계별 제안

원래 표는 2개 속도 배율(0.7/0.8) × 개발 seed 4개(2026/2028/2030/2031) × 장애물 수 3개(1/3/5) × 조건별 3반복 × 3군(BASE/OFF/Y)이다. **216회, 군별 72회**다. 동일 조건의 3반복에서 각 군이 첫째·둘째·셋째를 한 번씩 차지한다. Y는 기존 가중치와 경계 여유도 바꾸므로 OFF↔Y는 묶음 효과로 해석한다. [실제 매트릭스](configs/matrix.csv)

| 단계 | 실행안 · 이번 실행 0회 | 단계에서 결정할 내용 |
|---|---|---|
| 1. 소규모 예비 | 착수 조건 충족 후 seed 2026, 장애물 1, 0.7, 3군 각 1회. 각 30초 또는 1랩 | 새 domain/프로세스에서 동일 PF 초기화·TF authority·노이즈·단일 /drive·종료·점수·로그를 확인. 계측 유무에 따른 차이가 필요하면 같은 조건에서 쌍을 추가. 예비는 별도 집계. |
| 2. 세 군 비교 | 전체 216회를 기준안으로 유지. 축소안은 2028/2030, 1·3·5개, 0.7/0.8, 3군, 1반복 = **36회**. 조건마다 세 군을 모두 실행하고 12조건에 여섯 군 순서를 두 번씩 분배 | paired 결과와 실패·실제 배치·40 Hz 측정 범위를 보고 후보 결정. 단일 반복의 분산 추정은 보류. 공개 개발 조건에서 속도 배율과 후보를 확정해 다음 단계 전에 동결. |
| 3. 반복·일반화 | 예시로 2단계 결정에 쓰지 않은 개발 seed 2개 × 장애물 1·3·5 × 동결 배율 1개 × 최종 후보 및 고정 대조군 × 3반복 = **36회** | 후보 선정 전에 seed 분리 규칙을 정한다. 대조군도 같은 입력에서 반복하고 선후 순서를 균형화한다. 개발 seed를 평가장의 비공개 seed로 간주하지 않는다. |

어느 규모에서든 군별 맵·배치 ID·허용 센서 경로와 노이즈 조건·초기 pose·PF 수렴 기준·플래너 seed·속도 배율·CPU/기록 설정을 동일하게 한다. PF와 센서 RNG를 고정하기 어려우면 반복·분산과 실제 설정을 남긴다. 도달하지 못한 랩과 0랩/초기화 실패도 전체 시도 분모에 보존한다. 공식 시험은 공지의 단일 고정 설정과 세 장애물 조건을 따른다.

### 시간과 디스크 예산

- **확인값**은 회당 감독 상한 180초 또는 10랩, 준비 단계의 PF 검사 제한 75초, 빈 domain 탐색 2초다. PF 제한은 map/scaler 준비·정리까지 포함한 상한이 아니다. Berlin 실주행의 초기화 시간·로그율은 아직 측정되지 않았다. Step 4 OFF/Y smoke 프로파일 파일은 각각 데이터 161/163행, 전체 2,693/2,714 B였다.
- **시간 추정**은 단일 장비 순차 실행 기준이다. 216회가 모두 시간 상한까지 가면 주행 구간 합계 **10시간 48분**. 회당 초기화·정리 30–90초를 계획값으로 두면 추가 **1시간 48분–5시간 24분**, 합계 **12시간 36분–16시간 12분**이다. 10랩 조기 종료는 시간을 줄이고 재시도·PF 미수렴·센서 지연은 늘린다. 축소안 3+36+36회의 상한 주행 합계는 3시간 37분 30초, 동일 초기화 가정 포함 **4시간 15분–5시간 30분**이다.
- **로그 추정**은 rosbag·영상 없이 `--profile`로 180초를 달리는 예시다. events 120–300행/s × 40–100 B × 180초 ≈ 0.86–5.40 MB. 40 Hz × 180초 × (profile 약 17 B + trace 가정 40–90 B) ≈ 0.41–0.77 MB. ROS 텍스트·점수·덤프를 1–8 MB/run으로 가정하면 **약 2.3–14.2 MB/run, 216회 약 0.49–3.1 GB**(십진 단위)다. TF 재시도 등 진단 폭주 시 이 범위를 초과할 수 있다. bag/영상은 별도 예산으로 두고, 예비에서 `du -sb RUN_DIR`와 setup·첫 /drive·종료 시각으로 실측 대체한다.

## 5. 착수 조건과 Git 반영

B 운영 결선과 전체 노드 차등·H3 정지 발행·reset/escape·장시간 센서 부하 인수, 상태 추정·Perception의 noisy 센서와 GT-free TF 확인, 지도 지문·출발 조건·배치 미달 채점 합의가 예비 주행의 선행 항목이다. 실제 40 Hz·폐루프 점수는 인수 이후 측정한다. [담당자 인수 조건](HANDOFF.md) · [파일별 바이트·Git 범위](GIT_SCOPE.tsv)

WSL 저장소 루트에서 사용자가 실행할 제안 명령이다. 첫 명령은 인벤토리의 include 행에 있는 경로만 고른다. 출력에 원본 지도, 빌드/로그, 기존 사용자 문서가 없는지 확인할 수 있다.

```bash
awk -F '\t' '$1=="include" {print $3}' step5-prep-20261201/GIT_SCOPE.tsv
git --literal-pathspecs add --pathspec-from-file=<(awk -F '\t' '$1=="include" {print $3}' step5-prep-20261201/GIT_SCOPE.tsv)
git diff --cached --stat
git commit -m "docs: Berlin Step 5 사전 검증과 GT 의존성 감사 및 인수인계"
```
