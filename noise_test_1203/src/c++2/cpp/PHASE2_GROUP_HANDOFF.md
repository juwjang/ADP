# Phase 2 B 그룹 플래너 및 공동 검증 인수인계

작성: 2026-12-01 (Asia/Seoul). 후속 공동 검증용이며 운영/주행 승인이 아니다.

## 고정 커밋과 작업 범위

- OFF 기준 A: `f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029`
- OFF 기준 B: `1648c8bef7032cfe56c3152f4c86f2842333637b`
- Phase 2 결선 A: `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`
- B 구현 체크포인트: `08ac1279d927996930ca6fc9d5de548256d1b7ee` (이 문서를 포함한 최종 B 커밋은 `git rev-parse HEAD`로 확인).
- 브랜치: `주성호`. A merge/rebase, main/이주환/양철명 수정 없음.
- 이전 `68f406fee5d3af1c58331eac478a28b75a503b22` A 기반 182개 결과는
  PHASE1_NODE_INTEGRATION.md의 과거 결과다. 이번 고정 OFF 기준 실행과 다르다.
- 별도 첨부 PHASE2_HANDOFF_TO_B.md는 전달된 첨부 및 저장소에서 발견되지 않았다.
  사용자 작업 지시, 고정 A의 docs/handover/phase2 문서와 Phase 2 Python 실제 diff를 기준으로 했다.

기존 컨테이너 adp-cpp2-dev, 이미지 misys:forza_full, WSL Ubuntu-24.04를 재사용했다.
GCC 9.5.0, CMake 3.22.1, C++17, NumPy 1.24.4, SciPy 1.15.3,
ROS Humble. 수치 타깃의 `-fno-fast-math -ffp-contract=off` 유지.
A 참조 소스는 수정하지 않았고 기존 `.refs/a` (68f406f)도 이동하지 않았다.

## 구현과 전달 경로

| 파일/함수 | 변경 |
|---|---|
| include/group_planner.hpp: Options | merge=0, ramp_k=0, pair_w=0.0 추가 |
| src/group_planner.cpp: GroupPlanner::plan / search / visit | 같은 side run의 외측 목표 선택, run length, clip 이후 유효 clearance 반영; 기존 knot 생성/보정 유지 |
| 동일 함수 ramp_k 분기 | 전이 양 끝점 및 0.1m 샘플의 부호 있는 도로 유효 곡률 + cosine 2차 미분의 최대 절댓값을 세 번째 penalty에 적용 |
| 동일 함수 pair_w 분기 | 인접 반대 side 쌍의 통로 폭, deficit, proximity를 Python 순서로 합산; pair_w != 0 및 c_pref > 0 조건 |
| include/control_core.hpp: NodeConfig | grp_merge, grp_ramp_k, grp_pair_w를 A와 분리 보관 |
| src/control_core.cpp: options(p,c), ControlCore::waypoints | NodeConfig → Options → 실제 GroupPlanner 생성; 기존 grp_* 매핑 유지 |
| ../ros/adp_mppi_racer/src/node.cpp: Racer::Racer | ROS 정수/실수 선언 → NodeConfig → ControlCore |
| ../ros/adp_mppi_racer/src/mppi_parameters.inc | A의 squeeze 세 필드 선언 → MPPIParams |
| ControlCore::waypoints → make_planner | squeeze 포함 MPPIParams를 A 공개 factory에 전달; B에 squeeze 알고리즘 복제 없음 |

A params.hpp에는 B의 신규 세 필드가 없다. 공용 헤더와 GroupPlanner/evaluator 공개 계약은 변경하지 않았다.
OFF에서 기존 수치 연산·조합 순서·동점·기억·잠금 처리를 보존한다.
정지 latch, 형상 변경 정책, 자동 재출발 OFF를 유지한다.

| ROS 이름 | 타입 | 기본값 | Y | 단독 양수 시험 |
|---|---|---:|---:|---:|
| grp_merge | int | 0 | 1 | 기능별 0/1 |
| grp_ramp_k | int | 0 | 1 | 기능별 0/1 |
| grp_pair_w | double | 0.0 | 0.0 | 8.0 |
| margin_squeeze | int | 0 | 1 | A 시험 및 Y |
| squeeze_floor_d | double | 0.10 | 0.05 | 0.05 |
| squeeze_slack | double | 0.04 | 0.04 | 0.04 |

Control.Phase2ParametersReachActualGroup은 생성된 실제 GroupPlanner 내부 Options를 friend로 검사하고
장애물 제어 호출 후 실제 기억 생성을 확인한다. OFF=(0,0,0.0), Y=(1,1,0.0),
추가 pair=(1,1,8.0)을 검사한다. SqueezeValidationReachesAFactory는 floor=0일 때
ON 생성 실패/OFF 성공을 확인하여 A validation까지 전달됨을 검사한다.
ROS smoke는 GetParameters 서비스의 실제 타입·값과 메시지 송수신을 검사한다.

## 시험 설정

전체 필드와 callback 시각/shift/steer_now는 [PHASE2_TEST_SETTINGS.json](PHASE2_TEST_SETTINGS.json)에 있다.
clear/obstacle은 고정 A docs/handover/vectors의 원본 params, 상태, noise를 사용한다.
continuous는 원본 K=1024, T=30, dt=.05, 30콜백, time=i*.025,
shift=(i>0 and i%2==0), steer_now=0이며 동일 객체를 끝까지 유지한다.
clear/obstacle은 K=64, T=30. 모두 원본이 저장한 최종 noise를 주입한다.

Y override:
```text
grp_plan=1, grp_clearance=1, grp_merge=1, margin_squeeze=1, grp_ramp_k=1,
grp_cl_w=50.0, grp_c_min=0.05, squeeze_floor_d=0.05, bounds_margin=0.08,
grp_pair_w=0.0, squeeze_slack=0.04
```
Y+clip은 별도 시험이며 grp_clip=2, grp_clip_margin=0.05를 추가한다.
OFF/Y YAML은 `../ros/adp_mppi_racer/config/phase2_off.yaml`, `phase2_y.yaml`이다.
실험 설정 위에 적용하는 override이며 기본 launch는 변경하지 않았다.

추가 narrow는 원본 obstacle의 상태/noise를 쓰되 합성 원형 트랙 폭을 left=.6/right=1.3으로 설정하고
장애물 [4,4.3,-.05,.25], [5.5,5.8,-1.05,-.75], [6,6.3,-.35,-.05] (속도 0)를 쓴다.
7콜백 중 0부터 센 2/5에서 관측을 없애고, i*.025 시각/동일 shift 규칙을 사용한다.
Berlin 좌표나 운영 경로를 사용한 시험이 아니다.

## 실행 결과

| 시험 | 이번 환경 결과 |
|---|---|
| 고정 Phase 1 A+B Release | 183/183, 실패/skip 0, 55.43s |
| Phase 2 전체 Release | 188/188 (A 178 + B 10), 실패/skip 0, 257.17s |
| B 단독 최종 | 10/10, 실패/skip 0, 95.02s |
| B.ActualStep / B.ActualContinuous | 모두 통과, 기존 Python 기준/실제 B 연결 유지 |
| 기존 그룹 차등 | 3,150콜백 및 기존 정확 경계 41건 유지·통과 |
| Phase 2 B.Phase2Parity | 6,300 연속 + 1,260 표적 + 205 정확 경계 = 7,765콜백/검사 통과 |
| ASan+UBSan Debug | B.Boundaries, B.GroupExactEdges, B.ControlCore, B.Phase2Parity 4/4, 131.12s |
| 기존 Python | 120 passed, 0 skipped, 169.80s |
| Phase 2 Python | 133 passed, 2 skipped, 128.43s |
| ROS colcon | 실제 1 package build 성공 (약 66s) |
| ROS OFF smoke | 파라미터 타입/값, 160 drive 메시지, 정상 명령/단일 publisher/raw 구독/속도 갱신/stale 정지 통과 |
| ROS Y smoke | 동일 항목, 141 drive 메시지 통과 |

Phase 2 Python skip: test_combo.py의 Berlin waypoint 파일 미존재 및 외부 merge 패키지 미존재.
첫 Python 실행은 ROS overlay가 전달되지 않아 rclpy 시험도 skip되었다.
재현용 phase2_python.sh로 overlay를 보존한 최종 결과가 위 수치다. 시험 삭제/오차 완화 없음.
소요시간은 동시 빌드/시험 부하가 있는 환경의 값이며 40Hz 성능 판정에 쓰지 않는다.
Sanitizer는 변경 범위 시험이며 A 전체 sanitizer 회귀를 실행한 것은 아니다.

기능별 ON은 merge만, ramp만, pair_w=8만, merge+ramp, 세 기능 모두를 구분한다.
각 모드에서 clip 0/1/2, clearance, 기억/clear/관측 소실, 방향 전환/lock,
같은 side run/강제 교대/대칭/랩/빈·단일·다중/좁은 통로/곡률 부호,
c_pref=0 및 gap=0 gate와 exact switch-margin/half-even을 검사한다.
계획 유무/sides/n/기억 side/shape/순서는 정확 비교하며 나머지는
`abs(actual-reference) <= 1e-12 + 1e-9*abs(reference)`이다.
car_s는 공용 계약대로 A가 설정하며 실제 A/B 차등에서 별도로 비교한다.

## OFF 및 실제 A/B 결합 결과

A 측 `/tmp/adp-off-eNM27s`는 B 컨테이너에 없었다.
`test/phase2_trace.cpp`, `test/trace_build`, `test/phase2_joint.py`로 별도 재현 도구를 만들었다.
A 공식 payload와 직접 대조한 결과가 아니라, 고정 A/B 두 조합을 이 환경에서 실제 실행한 결과다.

| 입력 | 콜백 | OFF 비교 float64 요소 수 | OFF | Y / Y+clip Python 차등 최대 절대오차 |
|---|---:|---:|---|---:|
| clear | 1 | 8,028 | 동일 | 0 |
| obstacle | 1 | 8,043 | 동일 | 8.8818e-16 |
| continuous | 30 | 3,754,860 | 동일 | 1.0958e-8 |
| narrow | 7 | 56,351 | 동일 | 1.3188e-11 |

총 39콜백/3,827,282요소의 OFF 필드별 uint64 동일성 및 각 전체 .bin SHA-256 동일성을 확인했다.
요소에는 정수/Boolean 필드를 float64로 명시적으로 변환한 값도 포함한다.
[작은 결과 요약 및 SHA-256](test/phase2_joint_summary.json)에 필드별 최대오차가 있다.
최대 절대오차만으로 판정하지 않고 각 요소의 지정 상대/절대 허용식을 검사했다.

비교 필드: 후보 제어열, stage/total 비용, 후보 TTC, 가중치, 그룹 knots/sides/cost/n/car_s,
그룹 기억(s,d,side), 평균 제어열, 최종 궤적, steer_plan, steer/accel/speed/min_ttc/shield/cost.
숫자 요소를 개별 직렬화하며 포인터/객체 패딩/vector 객체 저장 공간은 비교하지 않는다.
Y/Y+clip의 양측 GroupPlanner는 실제 계산하며 그룹 응답 재생이 아니다.
기존 A 자체 시험의 그룹 응답 재생 결과와 이번 실제 B 연결 결과를 구분한다.
ROS smoke는 K=64/T=10/장애물 0의 메시지 시험이며 Y 수치 검증은 위 실제 A/B trace 시험이다.

## 재현: 소스 준비 (WSL 저장소 루트)

기존 worktree가 있으면 중복 생성하지 않는다. 기준 커밋을 임의로 최신화하지 않는다.
컨테이너 /work가 B checkout이며 아래 .refs도 그 bind 아래에서 보인다.
A 담당자는 신규 B 커밋을 별도 checkout으로 확보하고 /work에 대응시킬 수 있다.

```bash
git fetch origin
git worktree add --detach .refs/a-phase1 f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029
git worktree add --detach .refs/b-phase1 1648c8bef7032cfe56c3152f4c86f2842333637b
git worktree add --detach .refs/a-phase2 80ad37c9aa0b9e618c76e59eeefcb6db3750082c
docker exec -it adp-cpp2-dev bash
```

이후 명령은 컨테이너 내부 기준이다. 빌드/payload는 모두 /tmp에 둔다.

```bash
cmake -S /work/c++2/cpp -B /tmp/adp-phase2-release -DADP_A_SOURCE=/work/.refs/a-phase2/c++1/cpp -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/adp-phase2-release -j4
ctest --test-dir /tmp/adp-phase2-release -R '^B[.]' --output-on-failure
ctest --test-dir /tmp/adp-phase2-release --output-on-failure
# 기능별 B 단독 세부 출력
ctest --test-dir /tmp/adp-phase2-release -R 'B.Phase2Parity|B.ControlCore' -V
# A만 선택해서 재실행할 때
ctest --test-dir /tmp/adp-phase2-release -E '^B[.]' --output-on-failure
# 고정 Phase 1 기준
cmake -S /work/.refs/b-phase1/c++2/cpp -B /tmp/adp-phase1-fixed -DADP_A_SOURCE=/work/.refs/a-phase1/c++1/cpp -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/adp-phase1-fixed -j4
ctest --test-dir /tmp/adp-phase1-fixed --output-on-failure
```

```bash
cmake -S /work/c++2/cpp/test/trace_build -B /tmp/adp-trace-phase1 -DB_SOURCE=/work/.refs/b-phase1/c++2/cpp -DADP_A_SOURCE=/work/.refs/a-phase1/c++1/cpp -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/adp-trace-phase1 -j4
cmake -S /work/c++2/cpp/test/trace_build -B /tmp/adp-trace-phase2 -DB_SOURCE=/work/c++2/cpp -DADP_A_SOURCE=/work/.refs/a-phase2/c++1/cpp -DPHASE2=ON -DCMAKE_BUILD_TYPE=Release
cmake --build /tmp/adp-trace-phase2 -j4
python3 -B /work/c++2/cpp/test/phase2_joint.py /work/.refs/a-phase2 /tmp/adp-trace-phase1/phase2_trace /tmp/adp-trace-phase2/phase2_trace /tmp/adp-phase2-joint
bash /work/c++2/cpp/test/phase2_python.sh /work/c++2/python_reference
bash /work/c++2/cpp/test/phase2_python.sh /work/.refs/a-phase2/mppi/phase2
```

```bash
cmake -S /work/c++2/cpp -B /tmp/adp-phase2-sanitize -DADP_A_SOURCE=/work/.refs/a-phase2/c++1/cpp -DCMAKE_BUILD_TYPE=Debug -DCMAKE_CXX_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer' -DCMAKE_EXE_LINKER_FLAGS='-fsanitize=address,undefined'
cmake --build /tmp/adp-phase2-sanitize --target group_parity group_boundaries control_core_tests -j4
ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 ctest --test-dir /tmp/adp-phase2-sanitize -R 'B.Phase2Parity|B.ControlCore|B.Boundaries|B.GroupExactEdges' --output-on-failure
```

```bash
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
cd /tmp
colcon --log-base /tmp/adp-phase2-ros-log build --base-paths /work/c++2/ros/adp_mppi_racer --build-base /tmp/adp-phase2-ros-build --install-base /tmp/adp-phase2-ros-install --cmake-args -DADP_A_SOURCE=/work/.refs/a-phase2/c++1/cpp -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
source /tmp/adp-phase2-ros-install/setup.bash
ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python3 -B /work/c++2/ros/adp_mppi_racer/test/smoke.py off
ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python3 -B /work/c++2/ros/adp_mppi_racer/test/smoke.py y
```

## 로그/공동 검증 준비 및 잔여 작업

컨테이너 /tmp: adp-phase1-tests.log, adp-phase2-all.log, adp-phase2-b-final.log,
adp-phase2-san.log, adp-phase2-python-final.log, adp-phase2-joint.log,
adp-phase2-ros-build.log, adp-phase2-ros-off.log, adp-phase2-ros-y.log.
최종 기존 Python 120개 실행 결과는 실행 세션 출력에 있으며 재현 스크립트로 재생 가능하다.
대용량 입력/바이너리는 /tmp/adp-phase2-joint에만 있고 Git에 포함하지 않는다.

담당 A와 수행할 일:
1. 이 B 커밋과 지정 A 80ad37c를 A 컨테이너에서 결선하고 B 단독/OFF/Y 명령 재실행.
2. A 공식 OFF 도구/payload와 이번 결과의 공통 필드·입력 계약 직접 대조.
3. 외부 Berlin/merge 참조 자료를 확보한 뒤 skip 2개를 별도로 확인.

Phase 1 잔여 작업은 완료 처리하지 않았다: 전체 Python node 후처리/clock 차등,
모든 H3 malformed 경계, 완전한 escape 및 비유한 파라미터 경계, 명시적 리셋 정책,
세부 log/profile/report, 운영 K=1024/T=30 장시간 센서 부하 성능, Berlin 0/1/3/5 주행.
기존 H1/H3 코어 회귀를 유지했으나 전체 노드 안전성 인수시험을 대체하지 않는다.
자동 재출발은 비활성이고 Berlin 및 최종 운영 승인은 안전성 인수/공동 검증 이후다.
