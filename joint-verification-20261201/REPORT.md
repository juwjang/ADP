# ADP Phase 2 4단계 A/B 공동 검증

2026-12-01, 담당 A 환경. **고정 커밋의 Release 회귀, 공식 OFF, 실제 GroupPlanner Y/Y+clip 수치 차등, ROS build 및 메시지 smoke는 PASS다. 운영 승인은 BLOCKED다.** 아래 수치는 이번 실행에서 수집했다. 전체 노드 연속 차등 및 안전성 인수는 남아 있다.

## 소스와 실행 환경

| 역할 | detached worktree | 전체 커밋 |
|---|---|---|
| Phase 1 A | a1 | `f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029` |
| Phase 1 B | b1 | `1648c8bef7032cfe56c3152f4c86f2842333637b` |
| Phase 2 A | a2 | `80ad37c9aa0b9e618c76e59eeefcb6db3750082c` |
| Phase 2 B | b2 | `3325577bc20257c2d57f977ed04bb8ed22474734` |

- WSL worktree 상위 경로는 `/home/leejuwhan/shared_dir/adp-joint-20261201`, 컨테이너 경로는 `/home/misys/shared_dir/adp-joint-20261201`이다. 아래에서 `evidence/`는 그 하위 디렉터리다. 기존 컨테이너 `adp_cpp_dev`가 실행 중이었고 이미지 `misys:forza_full`, UID 1000 `misys`, 기본 저장소 `/home/leejuwhan/projects/ADP → /home/misys/ADP`와 shared_dir의 RW bind를 확인했다.
- 시작 시 기본 worktree 하나, `이주환` 브랜치, HEAD `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`, 미추적 `c++1/PHASE2_HANDOFF_TO_B.md` 한 개였다. `git fetch origin`으로 원격 추적 참조 main 및 주성호가 갱신됐다. 종료 시 기본 브랜치·HEAD는 같고 기존 인계 문서와 신규 `joint-verification-20261201/`가 미추적이다. 추적 파일 및 index 변경은 없다. 추가 worktree 네 곳 모두 detached, clean이다.
- `git show -s --format='%H %P' 3325577`의 단일 부모는 `5184c93520ac78f27f7aee4f1a200fde2dc993d6`이다. `git diff --name-status 5184c93 3325577`은 `A c++2/cpp/PHASE1_FINAL_VALIDATION.md`, `M c++2/cpp/test/control_core_test.cpp` 두 줄이다. H3 시험과 테스트용 접근자가 추가됐다.
- a2의 `c++1/HANDOVER_CURRENT.md`, `docs/handover/phase2/PHASE2.md`, b2의 `PHASE2_GROUP_HANDOFF.md`, `PHASE1_FINAL_VALIDATION.md`, `PHASE2_TEST_SETTINGS.json`, joint/trace/trace_build/summary/parity 및 두 YAML과 smoke 소스를 사용했다. 차등 기준 Python은 a2의 `mppi/phase2`다.
- `release1`, `release2`의 소스는 각각 `b1/c++2/cpp`, `b2/c++2/cpp`다. `ADP_A_SOURCE`는 각각 `a1/c++1/cpp`, `a2/c++1/cpp`의 절대 컨테이너 경로다. 두 trace 모두 b2의 테스트 드라이버를 사용하며 `B_SOURCE`와 A 라이브러리는 해당 단계의 것이다. ROS 패키지는 `b2/c++2/ros/adp_mppi_racer`를 a2와 결선했다.
- GCC/G++ 9.5.0, CMake 3.22.1. A 타깃은 `-std=c++17`, B 타깃은 `-std=gnu++17`를 사용했다. 모든 번역 단위에 `-O3 -DNDEBUG -fno-fast-math -ffp-contract=off`를 지정했다. 신규 CMake cache의 source와 실제 compile command를 검사했다. 각 Release 44개, 각 trace 15개, ROS 15개다. ROS의 `/usr/bin/c++`와 `/usr/bin/g++`는 같은 GCC 9.5.0 실행 파일이다. 최초 감사 스크립트가 실행 파일 이름 차이를 오류로 보고하여 파일 동일성 검사로 수정했다. 두 감사 로그를 보존했다. [컴파일 및 수치 감사 로그](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/audit.log)

## Release 및 H3

| 실행 | 등록 | PASS | 실패 / skip |
|---|---:|---:|---:|
| Phase 1 전체 | 183 (A 174 + B 9) | 183 | 0 / 0 |
| Phase 2 전체 | 188 (A 178 + B 10) | 188 | 0 / 0 |
| Phase 2 B 단독 재실행 | 10 | 10 | 0 / 0 |
| 기존 바이너리로 H3 GTest 필터 실행 | 1 | 1 | 0 / 0 |

B 단독 목록은 `B.ActualContinuous`, `B.PythonParity`, `B.Boundaries`, `B.ActualStep`, `B.ObservationsParity`, `B.EscapeParity`, `B.GroupExactEdges`, `B.ModuleEdges`, `B.ControlCore`, `B.Phase2Parity`다. Phase 1에는 마지막 항목을 제외한 9개가 등록됐다. 전체 A/B 등록 목록과 실행 로그를 각각 보존했다. [Phase 1 등록](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/registered1.log) · [Phase 2 등록](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/registered2.log) · [Phase 1 결과](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/ctest1.log) · [Phase 2 결과](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/ctest2.log) · [B 단독 상세](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/b-only.log)

`B.ControlCore` 내부 GTest 7개 중 `Control.H3MalformedResponseMatrixKeepsStopLatched`가 신규 시험이다. 스칼라 PP 질의, 후보 [K,T], 최종 [1,T] 세 지점에 잘못된 rank, 원소 부족, 초과, 빈 값, 예외를 각각 주입했다. 원본 필터 실행과 별도로 테스트 복사본에서 15개의 서로 다른 (stage,fault)를 모두 출력했다. 매번 hits=1, stop=1, latched=1이었다. 원본 단언은 후속 세 시각에서 재평가 호출 수 유지, 속도·조향 0, 조향 목표 0도 검사한다. [원본 GTest](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/h3.log) · [15개 조합과 실제 객체 검사](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/core-probe.log)

`B.Phase2Parity`는 180개 planner의 연속 비교 6,300건, 표적 1,260건, 추가 정확 경계 205건을 통과했다. merge 단독, ramp 단독, **pair_w=8.0 단독**, merge+ramp, **merge+ramp+pair_w=8.0**을 포함한다. 아래 Y/Y+clip의 pair_w는 모두 0.0이다.

## OFF 바이트 동등성

두 결선 모두 공식 도구 `collect.py`를 수정 없이 실행했다. 원본 공식 baseline 대 fresh Phase 1, 원본 대 fresh Phase 2, fresh Phase 1 대 fresh Phase 2의 **세 비교가 모두 64프레임·6,706필드·242,016,284바이트 동일**이었다. 각 결선은 A-replay 32프레임과 실제 B 32프레임을 포함한다. framed SHA-256은 `d816f04a5c0a63d168478b2474bcbfd910b9f24eb2692d9b2d5c0d70fda1b62a`이다. 신규 Phase 2 수집 바이너리는 최신 B의 라이브러리 및 생성된 테스트를 링크했다. 예전 Phase 1 B 결선 기록과 독립적인 실행이다. 동결 벡터 3개 및 생성 fixture 3개도 양쪽 모두 공식 입력 해시와 일치했다. [공식 Phase 1](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/official1.log) · [공식 Phase 2](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/official2.log) · [두 fresh 결과 비교](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/official-fresh-comparison.log)

B 원본 `phase2_joint.py`의 OFF는 39콜백, **3,827,282개** 필드 요소에서 uint64 표현이 동일했다. 아래 SHA는 각 시나리오의 전체 .bin에 대한 값이다. 전체 파일이 Phase 1·2 간 동일하고, 고정 b2에 기록된 네 SHA와도 각각 일치했다. OFF에서는 네 신규 스위치를 0/0/0/0.0으로 두고 벡터의 grp_plan=1, grp_clearance=1을 유지했다.

| 시나리오 | 콜백 | 필드 요소 | 전체 .bin SHA-256 |
|---|---:|---:|---|
| clear | 1 | 8,028 | `079570c5552280e6cda961c6f7df4e91ec96e842dcf4462301522c54542ccc9c` |
| obstacle | 1 | 8,043 | `551f27cf820178a5e6d5fc410a02abe1f63aeee589bc17c61d8abd8cb5938460` |
| continuous | 30 | 3,754,860 | `5dc8b0ea3b1eb1c6e55304e588d996d94cb18654a0ec72a1d44617a8810f71eb` |
| narrow | 7 | 56,351 | `92fc75f459d37ca49aa5485e239630d95401699c28a88ffd6248e2d68ea3c825` |

### A/B 수집 계약과 직접 대조

직접 대조 대상은 clear·obstacle·continuous에서 **양쪽 모두 실제 B를 사용한 32콜백**이다. 각 단계에서 B 원본 출력의 공통 3,770,931개 요소를 대응 A 필드와 비교했다. A의 int32/uint8은 해당 정수의 정확한 float64 표현으로 정규화했고 shape를 별도 검사했다. 모든 공통 요소의 uint64 표현이 일치했다. narrow는 B 측 7콜백으로 별도 검사했다. [필드별 대응·발생 수 및 입력 대조](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/cross.json)

| 항목 | A 공식 | B 원본 및 이번 대조 |
|---|---|---|
| 저장 형식 | 프레임별 schema.json + values.bin, 바이트 offset, <f8 / <i4 / u1 | 시나리오별 JSON + binary64 스트림, 요소 offset. 같은 프레임·shape·의미의 필드를 매핑했다. |
| 초기화·스케줄 | pre/post u, prev_u, idx 유무, 상태·관측·noise·shift·steer_now, 연속 시각 | 초기 u/prev_u 0, idx 없음. 트랙 좌표·폭·속도, 원본 파라미터 및 프레임 입력 직접 일치. 단일 A seed=1, B=2026이나 완성 noise 고정. A 단일 clock 미사용, B 단일 clock=0. 연속은 seed=2026, t=i×0.025, 양의 짝수에서 shift, steer_now=0. 플래너와 그룹 객체를 시나리오마다 한 번 생성했다. |
| 그룹·기억 | replay 또는 실제 B. group.*, group_memory.{s,d,side}, 쿼리별 s/dref | 실제 그룹의 knots_s/d, sides, n, car_s, cost, 순서 있는 memory 삼중항을 대응. B의 원본은 필드당 마지막 메타데이터를 가리키며 개별 evaluator 질의 이력은 A에 있다. 기대 상태 재주입 없음. |
| 후보와 투영 | noise, candidates [K,T,2], projection.idx/s/d [K,T] | 원본 B candidates 직접 일치. 추가 관찰로 후보 projection_idx 및 현재 idx 정확 비교. B 원본에 투영 s/d 없음. |
| 비용·평균 제어 | stage_cost, 항별 term.*, smoothness, total_costs, weights, u_after | B stage, totals, weights, mean_controls 직접 일치. 개별 항 및 smoothness는 B 원본 미수집. |
| 궤적·명령 | trajectory [T+1,4], steer_plan [T], steer/accel/speed/cost, 단일 fixture의 command.speed/steer | B의 궤적과 MPPI 반환 필드 직접 일치. A 단일 command.*는 fixture 후처리이며 B 원본에서 대응하는 최종 ROS 명령 수열은 미수집. |
| TTC·shield | candidate_ttc [K,T], 반환 min_ttc·shield | B ttc·min_ttc·shield 직접 일치. 별도 관찰기로 실제 최종 [1,T]도 검사했다. |
| 측면 기억·분기 | side_memory [M,8], obs_mode, group_present | B 원본은 그룹 기억을 기록한다. 추가 관찰기는 A 측면 기억의 6개 관측값·sign·시각, obs_mode·group_present까지 비교했다. |
| 범위 | A-replay 및 actual-B, clear·obstacle·continuous | B 원본은 실제 그룹, 위 3종과 narrow. A-replay와 실제 그룹의 출력 또는 서로 다른 포맷의 전체 해시를 서로 대조하지 않았다. |

## Y 및 Y+clip 실제 차등

기본 벡터에 grp_plan=1, grp_clearance=1, grp_merge=1, margin_squeeze=1, grp_ramp_k=1, grp_cl_w=50.0, grp_c_min=0.05, squeeze_floor_d=0.05, bounds_margin=0.08, grp_pair_w=0.0, squeeze_slack=0.04를 적용했다. Y+clip은 grp_clip=2, grp_clip_margin=0.05를 추가했다. 코드의 squeeze_floor_d 기본값은 0.10이다. 양측 모두 실제 GroupPlanner를 유지하며 고정 noise와 시각으로 연속 실행했다. 저장된 입력·세 모드의 전체 설정·스케줄을 b2의 PHASE2_TEST_SETTINGS.json과 대조했다.

| 시나리오 | 이번 Y 최대 절대오차 | 이번 Y+clip 최대 절대오차 | B 인계 문서의 기존 최대 |
|---|---:|---:|---:|
| clear | 0 | 0 | 0 |
| obstacle | 8.881784197001252e-16 | 8.881784197001252e-16 | 8.8818e-16 |
| continuous | 9.094947017729282e-13 | 9.094947017729282e-13 | 1.0958e-8 |
| narrow | 5.684341886080802e-14 | 5.684341886080802e-14 | 1.3188e-11 |

아래는 네 시나리오 전체에서 **유한값끼리** 구한 필드별 최대 절대오차다. 두 모드에서 각 최대값이 같았다. 시나리오·모드·필드별 값과 비유한 원소 수는 JSON에 있다. 이번 실행은 OpenBLAS 스레드를 1로 고정했다. B 보고와 오차 최댓값이 달라진 원인을 별도로 격리하지 않았다. [원본 도구 실행 결과](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/joint/summary.json) · [강화 비교 결과](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/strict.json)

| 필드 | Y / Y+clip 최대 절대오차 |
|---|---:|
| totals | 9.094947017729282e-13 |
| stage | 7.105427357601002e-14 |
| group_cost | 8.881784197001252e-16 |
| knots_d | 5.551115123125783e-17 |
| weights | 1.9780580980409037e-142 |
| candidates, car_s, cost, knots_s, mean_controls, memory, min_ttc, trajectory, ttc, steer_plan, steer, accel, speed | 각각 0 |
| n, sides, shield | 각각 정확 일치 |
| 추가 final_ttc, side_memory, projection_idx, idx, obs_mode, group_present | 유한 수치 오차 0, 인덱스·부호·분기 정확 일치 |

**비교기.** 원본 허용식이 actual=7 또는 −∞, reference=+∞에서 통과하는 것을 직접 재현했다. 강화 비교기는 유한 쌍에만 `abs(a-r) <= 1e-12 + 1e-9*abs(r)`를 적용하고 ±∞는 같은 부호끼리만 허용한다. NaN 쌍은 명시적 허용 필드에서만 가능하며 이번 joint 필드의 허용 목록은 비어 있다. 프레임 수·키·shape·offset, 인덱스·Boolean·방향·분기를 검사하고 OFF는 원소 비트와 전체 .bin SHA를 모두 확인한다. 32개 유한/비유한 정책 조합, 허용 경계 바로 안/밖, 방향·이산값, OFF signed zero, 손상 메타데이터 음성 대조를 통과했다. 기존 허용오차를 그대로 사용한 전체 12개 시나리오·모드 쌍에 실패가 없었다. [경계 시험](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/comparator-boundaries.log)

**최종 재평가 TTC.** 테스트 실행 파일에만 GNU ld `--wrap`을 사용해 원본 정적 라이브러리의 실제 `stage_costs(..., "final costs")` 호출을 한 번 전달하고 반환 배열을 복사했다. Python도 원본 `_stage_costs`의 [1,T] 반환을 기록했다. 별도 비용 재계산 없이 원 콜백당 1회의 배열·shape를 확인했다. OFF 39프레임의 단계 간 비트가 일치했고 Y 및 Y+clip 각각 39×30=1,170개가 통과했다. 모드별 815개 비유한 TTC, 355개 유한 TTC가 대응하고 유한 최대오차는 0이다. 모든 프레임·출력에서 배열 최솟값은 반환 min_ttc와 일치했다. 관찰기 추가 전후 원본 필드도 C++·Python 모두 비트 동일했다. [확장 필드별 결과](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/extra-strict.json)

**측면 기억과 clip 범위.** 고정 벡터는 side_keep=0, side_pref_w=0이어서 측면 기억이 비어 있다. 별도 narrow 입력에서 side_keep=1, side_pref_w=20.0, TTL=0.05로 설정하고 관측 소실을 연장했다. 실제 A/B와 Python의 Y·Y+clip 각 10콜백에서 측면 기억 행 수는 `3,3,3,3,3,3,3,3,3,0`, 그룹 기억 행 수는 `3,3,0,3,3,0,3,0,0,0`이었다. 측면 기억·부호·시각 최대오차 0, 필드 전체 최대오차 4.547473508864641e-13이다. 네 고정 입력에서는 Y와 Y+clip의 C++ 원본 출력 바이너리가 서로 같았다. 이 입력들로는 clip에 따른 주행 개선이나 명령 변화 크기를 판정할 수 없다. [추가 측면 기억 시퀀스](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/side/result.json)

## ROS 결선 및 운영 판정

Humble, f1tenth_ws, race_stack을 순서대로 source한 뒤 fresh colcon으로 adp_mppi_racer 1개 패키지를 빌드했다. 설치 prefix는 `evidence/ros/install/adp_mppi_racer`이다. 원본 smoke의 고정 /tmp 로그 이름 두 개만 신규 경로로 치환한 복사본을 썼다. ROS_LOCALHOST_ONLY=1, OFF domain 82, Y domain 83. K=64, T=10, 합성 원형 waypoint, 빈 tracked/raw 관측에서 OFF는 /drive 161개, Y는 163개를 수신했다. 양의 속도 명령, /drive publisher 1개, raw 구독 1개, 동일 형상의 속도 waypoint 갱신 뒤 계속된 양의 명령, stale pose 뒤 마지막 속도·조향 0이 모두 통과했다. smoke의 갱신 단언은 정확한 새 속도값이나 속도 추종률을 측정하지 않는다. [colcon 및 smoke](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/ros-build-smoke.log)

기본 smoke가 조회한 신규 파라미터 6개에 더해 domain 84·85에서 총 13개의 실제 서비스 타입·값을 조회했다. 아래 OFF는 ROS YAML과 노드 기본값의 조합이며 수치 OFF 벡터에서는 grp_plan/clearance가 각각 1이다. [ROS OFF 실측](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/ros/params-off/smoke.log) · [ROS Y 실측](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/ros/params-y/smoke.log)

| ROS 파라미터 | 타입 | 선언 기본값 / OFF | Y |
|---|---|---|---|
| grp_plan, grp_clearance, grp_merge, grp_ramp_k, margin_squeeze | integer | 각각 0 | 각각 1 |
| grp_pair_w | double | 0.0 | 0.0 |
| grp_cl_w | double | 1000.0 | 50.0 |
| grp_c_min, bounds_margin, squeeze_floor_d | double | 각각 0.10 | 0.05, 0.08, 0.05 |
| squeeze_slack | double | 0.04 | 0.04 |
| grp_clip / grp_clip_margin | integer / double | 0 / 0.10 | 0 / 0.10 |

B는 node.cpp의 PARAM → NodeConfig → ControlCore::waypoints → options(p,c) → GroupPlanner 경로다. A는 mppi_parameters.inc → MPPIParams → ControlCore::waypoints → make_planner → MPPI.params 경로다. 기존 `Control.Phase2ParametersReachActualGroup`과 `Control.SqueezeValidationReachesAFactory`가 통과했다. 테스트 전용 probe에서도 같은 Release 라이브러리로 waypoint를 로드한 후 실제 MPPI와 GroupPlanner 내부 값을 읽어 OFF/Y 모두 확인했다. 서비스 조회는 실행 중인 ROS 프로세스, 내부값 검사는 별도의 같은 코드 코어 프로세스에서 수행했다.

| 판정 | 항목 |
|---|---|
| PASS | 고정 커밋 결선, 전체 Release, B 단독, H3 15조합, 양식별 OFF, 공통 필드, 실제 Y/Y+clip, 비유한 비교, 최종 TTC, colcon, OFF/Y smoke |
| FAIL | 요청 범위의 제품 시험 및 수치 차등 0건. 기록할 최초 수치 불일치 없음. |
| PENDING | 전체 Python/C++ ROS 노드의 시간·명령 후처리 연속 차등, 실제 ROS에서 H3 fault stop 발행, 동일 rank의 잘못된 extent 추가 열거, reset·escape 경계, 상세 profiling 및 장시간 센서 부하 |
| BLOCKED | 실제 노드 안전성 인수와 운영·Berlin 주행 승인. 이번 smoke는 정상 및 stale 메시지 경로를 검증했다. |

전체 Python pytest와 Debug sanitizer는 이번 실행 범위 밖이다. B 인계의 Phase 2 Python 133 passed / 2 skipped(Berlin waypoint 및 외부 merge 패키지)와 sanitizer 4/4는 B의 과거 기록이다. Berlin 주행, 최적화, 운영 튜닝, 최종 이미지 제작은 미실행이다.

## 증거 보존과 재현

- 호스트 증거 루트는 `/home/leejuwhan/shared_dir/adp-joint-20261201/evidence`이다. `release{1,2}/`, `trace{1,2}/`, `ros/build/`에 cache·compile_commands·빌드가 있다. `ctest{1,2}-detail.log`, `b-only.log`, `h3.log`, `core-probe.log`에 시험별 결과가 있다.
- `official-reference/`에 원본 baseline·capture.hpp·collect.py·compare.py·입력 해시·REPRODUCE.txt 사본을 보존했다. `official{1,2}/`는 각 신규 payload, `official{1,2}-bin/`은 생성한 수집기 및 실행 로그다. `joint/`는 원본 B 입력·payload, `extra/`는 추가 관찰기 입력·payload, `side/`는 측면 기억 추가 입력·payload다. `ros/{off,y,params-off,params-y}/`에 노드·메시지별 로그가 있다. 원본 컨테이너의 `/tmp/adp-off-eNM27s`, `/tmp/adp-phase2verify-Fvn0se`, `/tmp/adp-gaps-Bp8axN`는 보존했다.
- 증거 디렉터리는 1.6G다. payload·도구·기준 사본 544개와 로그·결과 41개의 SHA-256을 다시 읽어 검증했다. 목록 자체의 SHA-256은 각각 `35e65405596187a96f9da6b85c001c90900b5b87b559b045b322815969bdf85f`, `66c80c4613b7f16e71510ccb5281604f6d4974d544df601bc28a451ff1c17900`이다. [payload·수집기별 SHA-256](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/payloads.sha256) · [로그·결과별 SHA-256](/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/logs.sha256)
- 기본 저장소의 신규 파일은 모두 이 보고서와 같은 디렉터리에 있다. `REPORT.md`는 결과, `run.sh`는 전체 재현, `release.sh`·`official.sh`는 각 고정 빌드·공식 비교, `strict.py`·`cross.py`는 비교 계약·양식 간 대조, `extra.py`·`observe.hpp`·`side.py`는 테스트 전용 TTC·인덱스·기억 관찰, `ros.sh`·`ros_params.py`·`core_probe.py`는 ROS 및 객체·H3 확인, `audit.py`·`hashes.sh`는 설정·관찰 투명성·해시 검사용이다. Git staging, commit, push는 수행하지 않았다.

네 worktree를 그대로 둔 상태에서 다음 명령으로 **새 결과 경로**에 다시 실행할 수 있다. 원본 /tmp가 없어져도 아래 명령은 증거 보관소의 공식 기준 사본을 사용한다. run.sh에 cmake, ctest, 두 OFF 도구, Python 차등, colcon, smoke와 SHA 검사의 실제 인수가 있다. 이번 최초 실행에서는 독립 빌드를 병행했고 재현 스크립트는 순차 실행한다. ROS 메시지 수와 실행 시간은 타이밍에 따라 달라질 수 있다. [전체 재현 스크립트](run.sh)

```bash
docker exec -u misys \
  -e REF=/home/misys/shared_dir/adp-joint-20261201/evidence/official-reference \
  adp_cpp_dev bash /home/misys/ADP/joint-verification-20261201/run.sh \
  /home/misys/shared_dir/adp-joint-20261201/reproduction-01
```

저장 증거의 해시만 재검사하려면 WSL에서 다음 명령을 사용한다.

```bash
cd /home/leejuwhan/shared_dir/adp-joint-20261201/evidence
sha256sum --quiet -c payloads.sha256
sha256sum --quiet -c logs.sha256
```

## 인수인계 시 증거 감사 (2026-12-01)

보존된 두 SHA-256 목록 자체의 해시와 전체 585개 항목(544 + 41)을 WSL에서 다시 읽어 확인했다. Release·B 단독·H3·OFF·교차 비교·최종 TTC·측면 기억·ROS smoke 로그의 판정과 본문 수치가 일치한다. 이번 감사에서는 빌드나 주행을 재실행하지 않았다. Git 전달용 요약 3개는 보관소 JSON의 바이트 동일 사본이다. [원본 trace의 엄격 비교](summary/strict.json) · [추가 관찰 필드](summary/extra-strict.json) · [양식 간 대조](summary/cross.json)

| 감사 질문 | 보존된 자료에서 확인한 범위 |
|---|---|
| B와 A의 최대오차 차이 | B 고정 커밋의 `test/phase2_joint_summary.json`과 A의 원본·강화 비교 요약 모두 최대 필드는 continuous의 totals다. B는 1.095759216696024e-8, A는 9.094947017729282e-13이다. A payload의 한 예는 0부터 센 콜백 29·후보 525에서 C++ 5439.377248820363, Python 5439.377248820362다. A의 두 비교기가 같은 최대값을 냈으므로 비유한값 패치는 이 차이를 설명하지 않는다. B 요약에는 mean_controls의 작은 차이(최대 1.290967333034132e-12)도 있고 A에서는 0이다. B 실행의 원시 Y 쌍·유효 BLAS 설정을 맞춘 대조 실험은 이 증거 세트에 없다. 원인은 **미확인**이다. |
| 고정 입력의 clip 효과 | 설정과 trace 소스에서 Y의 clip=0, Y+clip의 clip=2·margin=0.05가 실제 Options에 전달된다. 네 시나리오 모두 각 언어 안에서 두 모드의 원본 .bin과 필드 메타데이터 .json이 각각 동일하다. clear는 계획 0개다. obstacle 1/1, continuous 28/30, narrow 5/7콜백에서 그룹 계획이 있었다. 폭이 일정한 각 트랙에서 Y가 선택한 knots_d와 Y+clip 허용 구간 `[-right+half_width+0.05, left-half_width-0.05]` 사이의 최소 여유는 각각 1.19 m, 1.19 m, 약 0.12 m다. 따라서 선택된 목표를 벽 경계로 잘라낼 필요가 없었다. ramp 탐색, 탈락 후보 및 내부 벌점의 개별 변화는 기록되지 않아 전 후보의 분기 경로는 **미확인**이다. |
| OFF 요소 수 | 3,827,282는 네 시나리오에서 메타데이터를 통해 이름별로 대조한 요소의 합이다. 네 .bin 파일 길이의 합은 조합당 float64 3,841,480개다. writer가 한 프레임에서 그룹 evaluator 호출마다 값을 쓰고 같은 필드의 메타데이터를 갱신하기 때문이다. 전체 파일 SHA 검사는 앞서 쓴 값까지 포함한다. |
| 비교기 및 최종 TTC | `strict.py`의 유한/비유한 분리, 이산 필드와 기억 부호의 정확 비교, OFF 비트 비교를 코드·경계 로그와 대조했다. `comparator-boundaries.log`에는 기존 false PASS 재현과 잘못된 프레임 수·키·shape·offset 거부도 기록돼 있다. `observe.hpp`의 C++ 원 함수 전달과 `extra.py`의 Python 반환 관찰을 확인했다. 각 모드의 최종 배열 1,170개 중 비유한 815개는 모두 +∞였다. |
| 재현·영속성 | `run.sh`·`release.sh`·`ros.sh`는 컨테이너의 `/home/misys/shared_dir/adp-joint-20261201` 배치를 전제로 한다. ROS는 위의 Humble 설치와 f1tenth_ws·race_stack install overlay, C++ 수집기는 GNU 9.5.0·binutils(nm, ld --wrap)·CMake·Make·Eigen·GoogleTest·nlohmann-json, Python 쪽은 기존 NumPy/SciPy 등 프로젝트 의존성을 사용한다. `OUT`은 새 절대 경로여야 한다. `REF` 미지정 기본값은 컨테이너 /tmp이고 본문의 명령은 대신 bind의 보존 사본을 지정한다. 구성 단계별 실행 증거가 있으며 묶음 run.sh 전체의 별도 순차 실행 기록, 다른 PC로 복원한 기록, 외부 백업은 **미확인**이다. 호스트 shared_dir에 있는 증거는 컨테이너 수명과 분리되며 저장소 clone에는 포함되지 않는다. |
