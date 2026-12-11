# ADP 담당 A 인수인계 · CPU MPPI C++17

**2026-12-01 기준 Step 4 공동 수치 검증 및 Step 5-1~5-3 사전 준비를 완료했다.** 이주환의 A `80ad37c`와 주성호의 B `3325577`을 A 환경에서 결선해 전체 Release 188/188, 실제 GroupPlanner OFF/Y/Y+clip 차등, ROS OFF/Y smoke를 통과했다. 운영·Berlin 주행 승인은 보류 상태다. [고정 커밋](#part-6) · [Step 4 결과와 재현](#step-4) · [Berlin 사전 검증·착수 조건](#step-5-prep) · [잔여 작업](#part-29)

경로는 별도 표기가 없으면 ADP 루트 기준이다. 이하 `src/`, `include/`, `test/`, `tools/`는 **`c++1/cpp/` 아래**, Phase 1 Python 기준은 **`c++1/python_reference/mppi_racer/`**, Phase 2 기준은 **`mppi/phase2/mppi_racer/`**이다.

**읽는 순서** — 통합 담당자는 11–12절과 19–23절, 검증 담당자는 13–17절, 새 세션은 4절과 29–30절부터 읽는다.

## 목차

| 프로젝트 | 구현·검증 | 통합·인계 |
|---|---|---|
| [1 목표 및 배경](#part-1) | [11 공용 인터페이스와 실제 시그니처](#part-11) | [21 A/B 통합 준비 상태](#part-21) |
| [2 역할 분담](#part-2) | [12 자료형·소유권](#part-12) | [22 병목과 선행 의존성](#part-22) |
| [3 시스템 아키텍처](#part-3) | [13 수치 검증 원칙](#part-13) | [23 B와 합의할 사항](#part-23) |
| [4 개발 환경·실행](#part-4) | [14 단일 벡터](#part-14) | [24 A 독립 후속 작업](#part-24) |
| [5 저장소 구조](#part-5) | [15 연속 벡터](#part-15) | [25 Phase 2 검증 및 재현](#part-25) |
| [6 Git 기준점](#part-6) | [16 회귀 시험과 시험 목록](#part-16) | [26 최종 성능 검증](#part-26) |
| [7 커밋 이력](#part-7) | [17 성능과 한계](#part-17) | [27 EL 평가·제출](#part-27) |
| [8 진행 상태](#part-8) | [18 코드 리뷰](#part-18) | [28 종료·재개](#part-28) |
| [9 모듈별 구현](#part-9) | [19 결함·통합 위험](#part-19) | [29 우선순위 체크리스트](#part-29) |
| [10 함수 대응표](#part-10) | [20 디버깅 이력](#part-20) | [30 새 세션 프롬프트](#part-30) |

<a id="part-1"></a>

## 1. 프로젝트 목표 및 배경

닫힌 트랙에서 F1Tenth 차량이 속도를 추종하면서 벽·장애물과의 충돌을 피하도록 하는 Python CPU MPPI를 C++17로 옮긴다. 새 알고리즘의 성능을 겨루기 전에 같은 관측·noise·기억에서 기존 분기와 수치를 재현하는 것이 Phase 1의 목적이다. CPU 원본의 소스 기본값, 실험 override와 제출 설정은 별개다. 40 Hz 콜백은 25 ms 주기이고 예측 모델은 한 스텝 50 ms다. 역사 문서의 `pkg_h4_stuck`은 여기서는 Phase 1 참조 패키지, `pkg_h4_combo`는 `mppi/phase2/`에 대응한다. [설계 배경](../docs/handover/README.md) · [알고리즘](../docs/handover/ALGORITHM.md) · [파라미터와 적용값](../docs/handover/PARAMS.md)

<a id="part-2"></a>

## 2. 역할 분담

| 담당 | 산출물과 판정 경계 |
|---|---|
| A (C++ 1) | Track 기하, 후보 차량 모델, 비용·TTC·shield 계산, command 보조 함수, 상태형 MPPI와 수치 시험. `c++1/CHECKLIST.md` |
| B (C++ 2) | 그룹 탐색·기억·보간, raw 확정·병합, conditional deceleration, shield 정지 해소, ROS 노드와 메시지·발행. B 체크리스트는 이 작업 트리에 없으며 `git show origin/주성호:c++2/CHECKLIST.md`로 확인했다. 같은 역할 설명이 `docs/handover/phase2/CHECKLIST_B.md`에도 있다. |
| 공동 | 동일 헤더, 트랙 수명, 그룹 전달, 연속 상태, 명령 후처리와 실주행 시간 예산. `docs/handover/phase2/INTERFACE.md`는 당시의 제안이고 지금 컴파일되는 경계는 11절이다. |

<a id="part-3"></a>

## 3. 전체 시스템 아키텍처

`scaled waypoints → TrackGeometry`, `PF pose + odometry + tracked/raw → B 관측·시간·shift` → `SteeringObserver.estimate / 선택적 predict_state → Planner::step` → `GroupPlanner::plan → dref` → 후보 생성·rollout·재투영·채점 → 가중평균·재롤아웃 → `MPPIResult` → B의 최종 조향·속도 처리 → `/drive`. 상태와 장애물은 콜백 입력이고, 예측 궤적은 다음 측위 관측을 대신하지 않는다.

Python `node.py::control_cb`가 주기 누적으로 shift를 결정한다. 경로·pose·속도 미준비면 반환하고 pose가 오래되면 정지 명령을 발행한다. `step` 자체는 전달받은 shift를 따른다. `res.speed`는 평균 궤적 기반의 A 내부 shield 적용 속도다. B는 shield 시 `shield_command`, 선택적 강제 정지·정지 해소를, 평상시 가속 게인·lookahead·선택적 speed profile을 적용한다. 공통 상한 및 조향 LPF까지의 순서는 `node.py::control_cb/publish`를 따른다. 이 경로를 생략하면 벡터의 내부 속도와 ROS 발행 속도를 혼동하게 된다.

<a id="part-4"></a>

## 4. 개발 환경 및 실행 방법

| 확인 항목 | 이번 조회 결과 |
|---|---|
| 호스트 | WSL2 Linux, `/home/leejuwhan/projects/ADP` |
| 컨테이너 | `adp_cpp_dev` running, 이미지 `misys:forza_full`, 이미지 ID 앞자리 `81005880a61c`. 저장소가 `/home/misys/ADP`에 RW bind. 별도로 shared_dir, X11, shm, udev도 마운트됨. `docker inspect` 확인 |
| 컴파일 | 컨테이너 Ubuntu 22.04.4, G++ 9.5.0, CMake 3.22.1, Eigen3 3.4.0, GoogleTest 1.11.0, nlohmann/json 3.10.5. CMake 탐색 로그와 dpkg 조회 |
| Python | 3.10.12, NumPy 1.24.4, SciPy 1.15.3, Numba 0.60.0, pytest 6.2.5 |
| ROS | `/opt/ros/humble`, `ROS_DISTRO=humble`. `/home/misys/forza_ws/race_stack`에 원본 스택과 install 존재. 아래 overlay 적용 후 `ros2 pkg prefix`로 stack_master·race_manager·f110_msgs는 race_stack/install, ackermann_msgs는 f1tenth_ws/install에서 해석됨. 노드는 기동하지 않았다. |

WSL에서 다음 첫 줄로 셸에 들어가고 나머지는 컨테이너에서 실행한다. 작업 트리에 빌드 산출물을 남기지 않는다.

```bash
docker exec -it -w /home/misys/ADP/c++1/cpp adp_cpp_dev bash
b=$(mktemp -d /tmp/adp-review-XXXXXX)
cmake -S . -B "$b" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
cmake --build "$b" --parallel 4
ctest --test-dir "$b" -j3 --output-on-failure
"$b/step_tests" --gtest_filter='StepVector.*'
MPPI_MEASURE_CONTINUOUS=1 "$b/continuous_tests"
```

Python 기준만 재실행할 때는 같은 셸에서 다음을 사용한다. ROS 단위 시험까지 포함할 때는 28절의 setup을 먼저 읽는다.

```bash
cd /home/misys/ADP/c++1/python_reference
PYTHONDONTWRITEBYTECODE=1 NUMBA_CACHE_DIR="$b/pytest-numba" OPENBLAS_NUM_THREADS=1 \
  python3 -B -m pytest -p no:cacheprovider --basetemp="$b/pytest-temp" -q -rs test
```

<a id="part-5"></a>

## 5. 저장소 구조

| 위치 | 용도 |
|---|---|
| `c++1/cpp/include/mppi_racer/{types,params,interfaces}.hpp` | B도 포함 가능한 표준 C++ 자료형·파라미터·추상 계약 |
| `c++1/cpp/src/` | array, numeric, injection, track/periodic_spline, model, costs, command, mppi/mppi_stage/mppi_step. 헤더도 내부 구현이다. |
| `c++1/cpp/test/`, `tools/`, `CMakeLists.txt` | GoogleTest·공용 헤더 소비자·벡터 유틸리티, Python 기준 생성, CTest 등록. `cpp/README.md`에 단계별 대응표 |
| `c++1/python_reference/{mppi_racer,test}/` | A 기준 Python과 원본 시험. `mppi/mppi_racer/`에는 전체 Phase 1 패키지 |
| `docs/handover/{tools,vectors,phase2}/` | 원본 생성 계약, 동결 JSON 4개, 차기 계약·diff·체크리스트. 원본 `make_vectors.py`는 과거 작업공간 경로와 쓰기 경로를 가정하므로 기존 벡터 검증에 실행하지 않는다. |
| `mppi/phase2/`, `experiments/`, `sim_kit/` | Phase 2 Python 기준·시험, 실험 기록, 시뮬 평가 도구. 설치 절차는 `sim_kit/INSTALL.md`. `mppi/race_stack_patches/`와 컨테이너의 기존 race_stack은 구분한다. |

<a id="part-6"></a>

## 6. Git 브랜치 및 기준 커밋

Phase 1 OFF 기준은 A `이주환@f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029`와 B `주성호@1648c8bef7032cfe56c3152f4c86f2842333637b`다. Phase 2 Step 4 결선은 A `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`와 B `3325577bc20257c2d57f977ed04bb8ed22474734`다. B는 `5184c93520ac78f27f7aee4f1a200fde2dc993d6`의 직후 커밋으로 H3 시험과 검증 문서를 추가했다. 앞선 3단계에서는 Phase 1 B에 당시 A의 미커밋 변경을 빌드했다. 검증한 구현을 식별하는 `git diff -- c++1/cpp | sha256sum` 값은 `2552e03d54d6fc792929f0452792fb961ad6d74db7a1463162f2e590754e8355`다. H1·H2 결선 당시 기준은 A `68f406f`, B `d26fee1`였다. 다음 단락과 7절은 최초 코드 리뷰 당시 기록이다.

`이주환`의 HEAD와 **로컬에 저장된** upstream `origin/이주환`은 모두 `3a9ce7bb034fb9f31cbf87a20c1bb71a947e0850`, ahead/behind는 0/0이다. 실시간 서버 ref 조회나 fetch는 하지 않았다. 분기 기준은 `e2f7cdba51563c6039d60d5ce6d1c95d1143c477`. 검토 시작 시 staged·unstaged·untracked 모두 0개였다. 이번 저장소 산출물은 이 문서 한 개다. 기준에서 HEAD까지 변경 파일은 `c++1/cpp/` 아래에만 있다. `git diff --name-only e2f7cdb..HEAD`로 재확인할 수 있다.

<a id="part-7"></a>

## 7. 실제 커밋 이력

범위 `e2f7cdb..3a9ce7b`의 **전체 8건**을 오래된 순으로 적었다. `git log --format='%h %an | %cn | %s'`와 현재 Git user.name을 대조해 8건 모두 Author·Committer 표시명이 **이주환**임을 확인했다. 작성자·커미터의 이름 및 주소를 현재 Git 설정과 값으로도 대조했고 8/8 모두 일치했다. 주소 값은 생략한다. 이 확인은 Git 메타데이터 수준이다. 계정 인증이나 서명 검증을 수행한 결과는 아니다. 분기 준비 커밋 `e2f7cdb`의 두 표시명은 `juwjang`이며 아래 8건에 포함하지 않았다.

| 커밋 | 제목 |
|---|---|
| b6c7322 | feat: establish C++17 MPPI core foundation |
| 8ded870 | feat(track): port Phase 1 track geometry and verify against SciPy |
| 287792e | feat(model): port Phase 1 vehicle rollouts and verify NumPy and Numba parity |
| 5d62eeb | feat(costs): port Phase 1 CPU MPPI costs and verify against Python vectors |
| d2edd85 | feat(command): port Phase 1 command processing and verify steering observer replay |
| 00fa3a6 | feat(mppi): port Phase 1 planner internals and verify stage costs and memory |
| 9ee2c60 | feat(mppi): implement Phase 1 planner step and verify single-step parity |
| 3a9ce7b | test(mppi): verify Phase 1 state parity across 30 continuous callbacks |

<a id="part-8"></a>

## 8. 개발 진행 상황

| 상태 | 해당 범위와 증거 |
|---|---|
| 구현 완료 | A의 Phase 1 다섯 모듈 및 연결된 `MPPI::step`. `mppi_core` 정적 라이브러리 빌드 성공 |
| 독립 검증 완료 | 기하·모델·비용·명령·MPPI 상태, 그룹 불필요 경로, 고정 noise/시계 및 자체 seed 재현. 16절의 실제 시험 범위 |
| A 회귀 | Phase 1 최적화까지 174건. Phase 2 마진 시험 4건을 추가해 178/178 통과. H1 상태 보존·재투영, H2 공개 헤더 소비자, H3 오류 주입 9건, obstacle·30콜백 그룹 응답 재생 포함 |
| 실제 그룹 통합 | 3단계에서는 Phase 1 B로 실제 그룹 2/2 통과. 4단계에서는 최신 B로 전체 Release 188/188, B 단독 10/10 및 실제 그룹 Y/Y+clip 차등 통과 |
| B 독립 검증 | B 인계 기록상 raw/merge/cond 7,200콜백, stuck_release 3,600콜백, 그룹 기억 직접 비교 3,150콜백 통과. B 전체 Release 169/169 및 이후 추가 경계 시험 3건 별도 통과. [B 인수인계](https://github.com/juwjang/ADP/blob/d26fee1aea649cf300d3ea3034b80c713c9ddf15/c%2B%2B2/cpp/PHASE1_MODULES.md) |
| ROS·주행 인수 대기 | OFF/Y smoke에서 정상 발행·단일 publisher·raw 구독·속도 waypoint 갱신 후 발행 지속·stale 정지를 확인했다. 전체 노드 연속 차등, H3 오류 정지 발행, reset·escape, 장시간 센서 부하 및 Berlin 평가가 남았다. |
| A Phase 2 검증 완료 | 적응형 횡 마진 기본 OFF. Phase 1 대비 OFF payload와 ON Python 차등 결과는 [25절](#part-25)에 기록 |

<a id="part-9"></a>

## 9. 모듈별 구현 내용

- **Track**은 입력의 마지막에 첫 점을 연결한 현 길이로 매듭을 만들고 `nearest_even(length/spacing)`으로 표본 수를 정한다. 주기 spline의 도함수로 yaw·곡률을 계산하고 속도·폭은 선형 보간한다. 기본 투영 후보는 hint −3…+12, 거리 동점은 먼저 나온 점이다. 왼쪽이 +d, 상대 s는 반 바퀴 기준 shortest signed distance다. 검사 지점은 `src/periodic_spline.cpp::PeriodicSpline`, `src/track.cpp::project`이다.
- **Model**은 후보 축을 독립적으로 순회한다. 조향 목표 clip → 조향률 제한 → 속도·자세 적분. ST는 모든 미분을 같은 서브스텝 시작 상태에서 구한다. `v>=0.5`는 동역학, `v>v_switch`는 양의 가속 상한 적용이다. yaw rate·beta가 생략되면 원본 정상 상태 식으로 초기화한다. NumPy 경로 기본 1, Numba 경로 기본 2 substeps를 구분한다. `src/model.cpp::st_kernel`
- **Costs**는 `Field`의 우측 정렬 broadcast와 마지막 장애물 축 reduction을 사용한다. 위치는 장애물별 `vs*t, vd*t`로 예측한다. 종·횡 겹침, 벽 접촉의 엄격 부등호, nearest-even 중심 인덱스, 좌우 동점 왼쪽, 후보 장애물 거리 동점 첫 항을 보존한다. TTC 유효 조건은 `ahead>0 && gap_d<0 && closing>1e-3`, 이미 겹치면 `ahead<=0 && behind<=0 && gap_d<0`에서 0, 빈 장애물은 +inf다. shield는 `min_ttc<ttc_floor`에서만 켜진다. `src/costs.cpp`
- **Command**는 `estimate(now)`에서 직전 목표를 향해 `rate*max(0,now-time)`만큼 제한하고 시각을 갱신한다. `command`는 먼저 추정한 후 새 목표를 저장한다. `delay<=0`은 입력 상태·조향을 반환한다. 양수면 Model을 한 번 호출한다. `src/command.cpp`
- **MPPI**는 현재 투영과 그룹 준비 → 선택적 warm shift → side memory → 장애물 모드 및 noise 스케일 → 후보 → rollout → stage 및 smoothness → 가중평균 → 평균열 재롤아웃·TTC 순서다. noise는 정규 매듭 생성 후 채널별 스케일·선형 보간·후보 0의 noise를 0으로 덮어쓰기를 거친다. 주입은 완성 noise 경계다. fresh가 후미의 두 채널, PP가 후미의 조향, offset이 1번부터의 조향을 차례로 덮어쓴 뒤 clip한다. `src/mppi{,_stage,_step}.cpp`
- **합산과 상태**는 후보별 시간합에 갱신 전 prev_u를 쓴 smoothness를 더한다. terminal 가중치는 마지막 추종 비용에만 붙는다. 속도·위치 비용은 t+1, 차량 횡가속 비용은 시작 속도 t와 실제 조향 t를 쓴다. side preference 활성 위치에서는 기존 횡추종 항 일부를 차감한다. `exp(-(J-min(J))/lam)` 정규화 후 후보 축 가중평균을 u로, 첫 행의 복사본을 prev_u로 저장한다. 반환 cost는 후보 최소 J다. 궤적·조향 이력·TTC는 평균열 재롤아웃에서 얻는다.

<a id="part-10"></a>

## 10. Python → C++ 함수 대응표

표의 동일 이름은 실제 함수명이 같다. 공개 ROS API와 구별되는 A 내부 C++ 진입점도 포함했다.

| Python 파일·함수 | C++ 구현 위치·함수 |
|---|---|
| track.py · Track.__init__, 내부 interp | `track.cpp::TrackGeometry::TrackGeometry`, 내부 `linear`, `periodic_spline.cpp::PeriodicSpline::{PeriodicSpline,evaluate}` |
| Track.locate, project, s_diff | `TrackGeometry::{locate,project,s_diff}`, 배열 변형은 `track.hpp` |
| _segments_cross, 내부 cross, sight_distance | `track.cpp::{segments_cross,cross,sight_distance}` |
| model.py · rollout_with_steering_lag, rollout | `model.cpp` 동일 이름, `ModelRollout` 또는 `ModelBatch` 반환 |
| rollout_st, rollout_st_fast, _st_kernel, ST_PARAMS | `model.cpp::{rollout_st,rollout_st_fast,st_kernel}`, `model.hpp::STParams` |
| costs.py · tracking_cost, speed_cost, bounds_cost, wall_hit_cost, lateral_accel_cost | `src/costs.cpp`의 `mppi_racer::costs` 네임스페이스에 있는 동일 이름 함수 |
| obstacle_gaps, obstacle_cost, time_to_collision, ttc_cost, smoothness_cost | 위와 동일. gap은 `Gaps{ahead,behind,gap_d}`, smoothness는 [K] |
| shield_speed, shield_command, side_room, side_targets, side_pref_cost | 위와 동일. side_pref는 비용과 활성 마스크를 반환 |
| command.py · SteeringObserver.__init__, estimate, command | `command.hpp/.cpp::SteeringObserver` 생성자와 동명 메서드 |
| speed_command, lowpass, predict_state | `command.cpp` 동일 이름 |
| mppi.py · _wrap_angle, MPPI.__init__, _sample_noise | `mppi.cpp::wrap_angle, MPPI::MPPI, MPPI::sample_noise`와 `interpolate_noise` |
| pp_steering_plan, speed_profile, _frenet, _rollout, _update_side_memory | `mppi.cpp::MPPI::{pp_steering_plan,speed_profile,frenet,rollout,update_side_memory}` |
| _stage_costs, step, 내부 mark | `mppi_stage.cpp::stage_costs`, `mppi_step.cpp::step/run_step/make_candidates` 및 지역 mark. step_traced도 같은 run_step 사용 |

<a id="part-11"></a>

## 11. 공용 인터페이스 및 실제 시그니처

노드용 진입점은 [runtime.hpp](cpp/include/mppi_racer/runtime.hpp)와 `mppi_core`다. 생성·bind·속도 갱신 예시는 [C++ README](cpp/README.md), B 어댑터 이관은 [21절](#part-21)을 따른다. 아래 표와 시그니처는 기초 계약 및 내부 계산 경계를 설명한다.

네임스페이스는 `mppi_racer`다. `include/mppi_racer/types.hpp`에서 `Array=std::vector<double>`, `Trajectory=std::vector<std::array<double,4>>`이다.

| 자료형 | 실제 필드 순서와 의미 |
|---|---|
| Obstacle | double s_start, s_end, d_lo, d_hi, vs, vd. d_lo=d_right, d_hi=d_left. m 및 m/s |
| State / Control | double x,y,yaw,v (m,rad,m/s) / double steer,accel (rad,m/s²) |
| Track | double length,spacing, int n, Array s,x,y,vx,d_left,d_right,psi,cos_psi,sin_psi,kappa. 재샘플 표본 |
| GroupPlan | Array knots_s,knots_d, vector<int> sides, double cost, int n, double car_s. knots_s는 차 기준 거리, sides는 장애물 순서대로 ±1, car_s는 A가 투영 후 설정 |
| MPPIParams | `params.hpp`의 Phase 1의 83개 int/double 필드와 A의 Phase 2 필드 3개(25절). 기본 horizon=30, samples=1024, dt=.05, model_st_substeps=0, grp_plan=0. 연속 벡터는 ST=2, grp_plan=1 등 override 사용. `Parameters.Phase1Dataclass` |
| MPPIResult | double steer,accel,speed, Trajectory traj, Array steer_plan, double min_ttc, bool shield, double cost |
| Profile | `interfaces.hpp`의 `std::map<std::string,double>`, 구간별 ms |
| Command | 해당 이름의 C++ 클래스·공용 구조체는 없다. 아래 내부 free function과 SteeringObserver가 현재 API다. |

공용 가상 함수 (`interfaces.hpp`, 두 클래스 모두 virtual destructor).

```cpp
// GroupPlanner
virtual std::optional<GroupPlan> plan(double car_s, double car_d, double v,
                                      const std::vector<Obstacle>& obstacles) = 0;
virtual void clear_memory() = 0;
// Planner
virtual MPPIResult step(const State& state, const std::vector<Obstacle>& obstacles,
                        bool shift = true, std::optional<double> steer_now = std::nullopt,
                        Profile* profile = nullptr) = 0;
```

A 내부의 실제 결선 선언 요약 (`src/{mppi,track,command}.hpp`). `GroupGuide`는 car_s와 캡처된 평가 함수를 한 스텝 동안 보관한다.

```cpp
// MPPI
MPPI(const TrackGeometry& geometry, MPPIParams params = {},
     std::optional<std::uint64_t> seed = {}, Clock clock = {});
using GroupEvaluator = std::function<costs::Field(const GroupPlan&, const costs::Field&)>;
void bind_group_planner(GroupPlanner& planner, GroupEvaluator evaluate);
double speed_profile(int idx) const;
// GroupGuide members
double car_s;
std::function<costs::Field(const costs::Field&)> evaluate;
// TrackGeometry
TrackGeometry(const Array& x, const Array& y, const Array& vx,
              const Array& left, const Array& right, double spacing = 0.1);
const Track& data() const;
int locate(double x, double y) const;
Projection project(double x, double y, int hint, int back = 3, int fwd = 12) const;
double s_diff(double a, double b) const;
// command.hpp
explicit SteeringObserver(double rate); // members: rate, angle, target, optional<double> time
double estimate(double now);
void command(double target, double now);
double speed_command(double v, double accel, double k_accel, double k_brake, double v_max);
double lowpass(double prev, double next, double alpha);
std::pair<State,double> predict_state(const State& state, double steer_est, double steer_cmd,
    double accel, double delay, double wheelbase, double v_max, double steer_max, double steer_rate_max);
```

Python `group_plan.py::dref_profile(knots_s,knots_d,s_rel)`은 right searchsorted와 코사인 보간을 사용한다. 공용 C++ 헤더에는 이 이름의 함수가 없다. A 내부 evaluator가 평가를 B로 넘긴다. PP 스칼라는 `((li-idx0) mod n)*spacing`인 전방 거리, stage는 `s_diff(s,car_s)`인 부호 거리 [K,T], 최종 재롤아웃은 [1,T]다. 두 상대 s 정의는 랩 경계에서 구별한다. 유효 계획 없음은 nullopt. 그룹 ON이며 관측이 있는데 planner 연결이 없으면 logic_error, 유효 계획이 없으면 해당 콜백은 그룹 가이드 없이 동작한다.

<a id="part-12"></a>

## 12. 내부 자료형 및 객체 소유권

`array.hpp::DenseArray<Value,Rank>`는 C-order 연속 메모리를 소유하고 축별 extent, 곱 overflow와 at의 인덱스를 검사한다. 후보·noise [K,T,2], traj [K,T+1,4], actual steer [K,T]. `costs.hpp::Field`는 동적 Shape·Array를 소유하고 scalar shape는 {}, 빈 장애물은 마지막 extent 0이다. `StepTrace`는 시험용 중간값을 소유한다. `NoiseSource`는 NoiseRequest를 받아 최종 Noise를 값으로, Clock은 monotonic 초를 double로 반환한다.

MPPI는 params·u·prev_u·idx·times·RNG·정규분포·측면 기억을 소유한다. **TrackGeometry는 const 참조, GroupPlanner는 비소유 포인터**다. 반환 GroupPlan은 evaluator와 함께 값으로 캡처하지만 evaluator 자체가 캡처하는 외부 객체의 수명까지 연장되지는 않는다. 권장 조립 순서는 트랙과 실제 그룹 플래너 생성 → MPPI 생성·bind → 콜백 등록이다. 종료 시 콜백을 멈추고 역순 파괴한다. step을 호출할 수 있는 동안 이 객체들을 이동·교체하지 않는다. A와 B가 트랙 갱신을 받는 경우는 19·23절의 별도 상태 전이로 다룬다.


<a id="part-13"></a>

## 13. 수치 검증 원칙

`numeric.cpp::matches_reference`는 유한한 reference에 대해 `abs(actual-reference) <= 1e-12 + 1e-9*abs(reference)`를 적용한다. NaN은 NaN끼리, 무한대는 부호까지 비교한다. 정수 인덱스·축·논리 마스크·shield는 정확 일치다. `numpy_sum`은 연속 float64 축의 8개 누산기와 128개 초과 분할을 사용한다. `np.tensordot`은 후보 축 순차 double 누산으로 대응하므로 서로 다른 BLAS 결과까지 bit 동일을 요구하지 않는다. 같은 C++ 빌드의 결정성, Python과의 허용 오차 비교, 2단계 OFF의 동일 빌드 바이트 비교는 별개다.

`tools/defaults_test.py`는 Python AST에서 필드명·타입·기본값 시험을 생성한다. track/model/costs/command/mppi_internal/step/continuous 각각의 `*_reference.py`는 빌드 폴더에만 보조값을 만든다. `test/vector_io.cpp`는 중첩 형상과 비유한 문자열을 읽는다. Track의 이상적 원과 재샘플링 격자 사이 물리 근사, `Step.RotatedEllipseSeam`의 서로 다른 격자 간 metamorphic 허용치는 같은 입력의 Python↔C++ 수치 판정과 용도가 다르다. 같은 격자의 seam은 별도로 공통 허용식을 쓴다.

<a id="part-14"></a>

## 14. 단일 벡터 검증 결과

`StepVector.Clear/Obstacle`은 [64,30,2] noise만 샘플 경계에 주입해 C++ 후보부터 만든다. clear는 grp_plan=1이지만 관측이 비어 그룹을 호출하지 않는다. obstacle은 Python의 B 계획과 dref 응답을 재생하면서 A가 전달한 인자도 대조한다. `StepVector.Boundaries`는 TTC 0.499999, 0.5, 0.500001의 엄격한 shield 경계를 확인한다. `boundaries.json`의 escape_history는 B의 정지 해소까지 C++로 실행한 증거가 아니다.

| 최대 절대오차 | clear | obstacle |
|---|---:|---:|
| 후보 | 2.193e-15 | 7.494e-16 |
| stage | 4.974e-14 | 2.274e-13 |
| 후보별 총비용 | 1.705e-13 | 9.095e-13 |
| 가중치 | 1.778e-23 | 1.123e-244 |
| 평균 제어열 | 0 | 7.494e-16 |
| 평균열 궤적 | 0 | 4.441e-16 |
| 후보 TTC | 0 | 3.553e-15 |

두 벡터의 1,920개 투영 인덱스가 각각 정확히 일치했다. clear의 최종 min_ttc=+inf, shield=false, 내부 속도 약 2.1575454, obstacle의 min_ttc 약 0.2239886, shield=true, 내부 속도 1.5다. 단일 벡터의 final_command는 생성기의 lookahead=6 등 지정 후처리 조건으로 확인했다. 실제 B 노드 발행 시험은 남아 있다. 근거는 `test/step_test.cpp::vector_step`, `docs/handover/TEST_VECTORS.md`, 이번 `step.log`다.

<a id="part-15"></a>

## 15. 30콜백 연속 검증 결과

`docs/handover/tools/make_vectors.py::run_continuous`의 83개 설정·확정 관측·원본 noise[30,1024,30,2]를 사용한다. 0부터 센 i에서 `now=i*.025`, `shift=(i>0 && i%2==0)`, `steer_now=0`. `rng_normal[64]`는 별도 NumPy RNG 진단이다. 원본에는 steer/accel/cost/min_ttc/shield/trajectory/mean_controls/전후 prev_u/idx/group/group_memory/raw가 있다. 후보·개별 비용·가중치·실제 조향 이력·내부 속도 등은 `tools/continuous_reference.py`의 별도 Python 기준을 쓴다. 원본 메타데이터 NumPy 2.4.6, SciPy 1.17.1, numba_fast=false에 따라 추가 기준은 Numba를 끈다. final_command 및 후처리 계약은 이 연속 파일에 없다.

`continuous_test.cpp::replay_sequence`는 루프 **밖**에서 MPPI를 생성하고, 이전 기대 mean_controls는 비교에만 읽는다. 전후 u·prev_u, 0번 후보의 shift, 계산된 인덱스·비용·최종 결과 모두 각 콜백에서 비교한다. 고정 noise를 해제한 다음 C++의 다음 sample을 같은 seed의 새 C++ 인스턴스와 비교한다. 운영 난수열의 NumPy 호환성을 가정하지 않는다.

| 실제 1부터 센 콜백 | 1–2 | 3–20 | 21–30 |
|---|---|---|---|
| 관측 수 / shield | 0 / OFF | 1 / ON | 1 / ON, TTC=0 |
| idx | 0–1 | 2–19 | 20–29 |
| B 경계 | 호출 0 | 매회 1 | 매회 1 |

총 shift 14회, plan 28회, clear 0회, 그룹 상대 s 질의 896회다. side_keep와 obs_fallback 모두 OFF이므로 원본 30회 내 A 기억은 비고 시계 조회도 0이다. `Continuous.MissingObservationsReleaseShieldAndExpireMemory`는 별도 5콜백으로 활성 측면 기억, 관측 순서 변경, 관측 소실, shield 해제, clear와 TTL 만료를 확인한다. 이 대역은 실제 B의 탐색·기억 배열을 만들지 않는다.

새 빌드의 최대오차 (콜백 1부터, 배열 첨자 0부터). 전체 투영 921,600개와 종료 인덱스·shield 30개씩 정확 일치. 후보는 추가 Python 기준과 오차 0, stage 9.948e-14 (7,[594,29]), 총비용 9.095e-13 (30,[525]), 가중치 1.032e-142 (7,[594]), 원본 평균열 5.640e-13 (16,[17,1]), 궤적 1.181e-13 (15,[30,3]), 반환 cost 5.059e-12 (17), min_ttc 4.247e-15 (16)다. 마지막 prev_u=[0.32012142376821701,7.9669135805982663], idx=29, cost=4357.4795737579316, speed=1.5, TTC=0. 마지막 u 전 배열 최대오차 1.679e-13. 허용식 위반은 0건이었다. 항목별 전체 출력은 4절의 continuous_tests로 재생한다.

<a id="part-16"></a>

## 16. 전체 회귀 시험 결과

| 단계 | 검증 결과 | 검증 당시 빌드 경로(컨테이너) |
|---|---|---|
| 환경 복구, `a6ca78d` | A Release 162/162, 6.35초 | `/tmp/adp-a-release-S6jDZt` |
| H3, `564bf1b`에 반영 | 171/171, 6.82초. PP 스칼라·후보 비용·최종 재평가 각각 shape 오류와 짧은·긴 버퍼를 주입 | `/tmp/adp-h3-release-ATy6jW` |
| H1·H2, `68f406f`에 반영 | 173/173, 8.79초. `Runtime.PublicConsumer`, `SpeedProfileUpdate.PreservesStateAndReprojectsOnNextCallback` 추가 | `/tmp/adp-h1h2-release-urNrb9` |
| 같은 A 변경분 + B `d26fee1` | 실제 그룹 `actual_step`·`actual_continuous` 빌드 후 CTest 2/2, 24.22초 | `/tmp/adp-h1h2-integration-Ndxum3/build` |
| Phase 1 OFF 기준, A `f4b4e45` + B `1648c8b` | A 174/174, 실제 B 그룹 2/2 | `/tmp/adp-off-eNM27s/build` |
| 3단계 당시 A 작업 트리 + Phase 1 B | A 178/178, 실제 B 그룹 2/2. 양쪽 모두 실패 0, skip 0 | `/tmp/adp-phase2verify-Fvn0se/build` |
| 4단계 Phase 1 / Phase 2 결선 | 전체 183/183 (A 174 + B 9) / 188/188 (A 178 + B 10). B 단독 10/10, H3는 B.ControlCore 안의 GTest에서 15조합 통과 | `/home/misys/shared_dir/adp-joint-20261201/evidence/release1`, 같은 경로의 `release2` |

위 네 차례의 초기 실행도 실패 0, skip 0이다. 마지막 A 빌드의 core 소스 9개 모두 C++17, `-fno-fast-math -ffp-contract=off`를 확인했다. 아래 상세 색인과 측정치는 최초 `3a9ce7b` 리뷰의 162건이다.

기존 빌드와 다른 컨테이너 경로 `/tmp/adp-handover-CVFS3T`에서 GNU 9.5.0으로 configure, build 100% 성공. `CMakeFiles/mppi_core.dir/flags.make` 실측은 `-O3 -DNDEBUG -fno-fast-math -ffp-contract=off -std=c++17`. `ctest -j3 --output-on-failure` **총 162, 통과 162, 실패 0, skip 0, 9.61초**. 최초 실패 없음. 이전 5-C1의 162/162와 건수·판정 일치. 이전 7.32초는 당시 실행 시간이다. 재현 로그는 해당 임시 경로의 config.log, build.log, ctest.log, discovery.json, step.log, continuous.log다.

별도 순수 Python `pytest -q -rs test` 결과는 **119 passed, 1 skipped, 34.60초**. ROS를 source하지 않아 `test_node_publish.py`의 rclpy import에서 skip했다. 세 ROS setup을 읽은 별도 셸에서 그 파일만 실행해 **1 passed, 1.03초**를 확인했다. 이 시험은 fake publisher와 고정 clock으로 비상 정지 시 observer 갱신을 확인한다.

| CTest 실행 파일 | 개수 | 판정 목적 / Python 대응 |
|---|---:|---|
| public_consumer + foundation_tests | 1+11 | B 헤더만으로 선언·컴파일. 83개 기본값·타입, modulo·반올림·허용식·비유한값, C-order와 JSON 4개의 계약 |
| track_tests | 16 | test_track, test_projection_equivalence. SciPy 위치·도함수·곡률, 속도·폭·인덱스와 랩 경계 |
| model_tests | 33 | test_model 및 추가 분기. 각 후보·각 시간·4상태와 실제 조향, 동역학 전환, 초기 r/β 및 substeps |
| costs_tests | 39 | test_costs, test_ttc_overlap, test_wall_hit, test_shield_fix, test_side_pref 순수 항. 마스크와 reduction, 독립 재채점 |
| command_tests | 12 | test_command, test_steering_observer. 연속 시각·목표 교체·제동 게인·예측 |
| mppi_internal_tests | 24 | test_mppi/side_pref/exploration 중 내부 경계. 고정 noise·RNG·PP·Frenet·side TTL·중간항 |
| step_tests | 24 | 단일 벡터, test_mppi 폐루프·후보, test_exploration, test_side_pref의 step 7조건, test_profiling |
| continuous_tests | 2 | 원본 30회와 별도 5회 전이. 호출 전후 상태·그룹 경계·RNG를 검증 |

**시험 설계 해석.** `CostVectors`와 `MPPIInternal.*StoredCandidates`는 저장 후보로 하위 단계를 격리한다. `StepVector`와 `Continuous`가 후보 생성까지 독립 실행하므로 전자를 end-to-end 증거로 합산하지 않는다. `StepPlant`는 고정 NumPy 매듭과 단순 bicycle plant의 폐루프다. B 보간 응답 재생은 상대 s 입력의 형상·값 확인 후 수행한다. 운영 라이브러리의 소스 목록에는 JSON, GTest, 고정 fixture 경로가 없다. 인공 원형·타원 트랙 상수는 시험에서 쓴다. 기준 커밋부터 원본 벡터·Python diff는 비어 있다. fail을 숨기기 위한 허용 오차 변경이나 운영 데이터 대체의 근거를 찾지 못했다. 남은 시험 공백은 19절과 23절에 적었다.

<details>
<summary>CTest 개별 시험 색인 162건 (계열명과 사례명)</summary>

아래 표의 계열명과 사례명을 점으로 이으면 실제 CTest 이름이다. 매개변수화된 시험은 공통 메서드 뒤에 각 입력 사례가 붙는다. 위 표의 판정 항목과 함께 보면 실행 파일, 비교 대상, 개별 조건을 복원할 수 있다. 새 빌드에서는 `ctest --test-dir "$b" -N`으로 조회한다.

| 계열 | 수 | 개별 사례 |
|---|---:|---|
| Numeric | 3 | `PythonModulo`, `NearestEven`, `ReferenceTolerance` |
| Arrays | 1 | `COrderAndEmptyAxes` |
| Injection | 1 | `FixedNoiseAndClock` |
| VectorIO | 1 | `NonfiniteAndExactTypes` |
| Vectors | 4 | `Clear`, `Obstacle`, `Continuous`, `Boundaries` |
| Parameters | 1 | `Phase1Dataclass` |
| Track | 9 | `ResampledTrackLengthAndSpacing`, `HeadingAndCurvatureOfCircle`, `LocateReturnsNearestIndex`, `ProjectPointInsideCircleHasPositiveD`, `ProjectFollowsHintForwardAcrossLapBoundary`, `ProjectKeepsInputShape`, `SpeedAndBoundsAreInterpolated`, `SDiffWrapsToShortestSignedDistance`, `SightDistanceStraightIsMaxAndCircleIsLimited` |
| TrackOracle | 1 | `SplineAndResampledFields` |
| TrackEdges | 4 | `TiesAndCandidateEndpoints`, `RejectsDuplicatesAndInvalidSampling`, `BroadcastAndEmptyQueries`, `SegmentIntersectionBoundaries` |
| Windows/ProjectionEquivalence | 2 | 메서드 `MatchesOriginalSearchAtLapBoundary/` 뒤에 `0`, `1` |
| Model | 4 | `ErrorSummary`, `BoundaryPredicates`, `BothSTEntriesWithSameSubstepsAndProperties`, `EmptyAxesAndChannelValidation` |
| Phase1/ModelReference | 29 | 메서드 `MatchesEverySample/` 뒤에 `acceleration_integrates_speed`, `beta_only`, `braking_crossing`, `constant_steer_follows_circle_of_bicycle_radius`, `custom_1`, `custom_2`, `different_defaults`, `dynamic_above`, `dynamic_below`, `dynamic_equal`, `infinite_steering_rate_matches_plain_rollout`, `nonfinite`, `power_above`, `power_below`, `power_crossing`, `power_equal`, `rollout_shape_and_initial_state`, `rollout_st_fast_matches_numpy_version`, `rollout_st_straight_line_and_matches_kinematics_at_low_speed`, `speed_is_clipped_between_zero_and_v_max`, `speed_limits`, `steering_is_clipped_to_limit`, `steering_lag_limits_rate_of_actual_steering`, `steering_lag_starts_from_current_steering_angle`, `steering_lag_turns_less_than_instant_steering`, `substep_crossing`, `understeer_reduces_yaw_rate_only_when_enabled`, `yaw_only`, `zero_input_goes_straight_at_constant_speed` |
| CostReferenceEdges | 1 | `PerObstacleMasksBeforeReduction` |
| CostVectors | 4 | `Clear`, `Obstacle`, `Boundaries`, `ErrorSummary` |
| Phase1/CostReference | 34 | 메서드 `MatchesPython/` 뒤에 `bounds_cost_zero_inside_and_positive_near_or_past_boundary`, `default_flag_is_off`, `edge_contracts`, `existing_overlap_is_zero_ttc_even_when_stopped`, `fix_allows_start_from_standstill`, `fix_identical_when_moving_fast_or_plan_slower`, `fix_off_is_old_behavior`, `gaps_ahead_of_static_obstacle_in_same_lane`, `gaps_lateral_clearance_when_passing_on_the_left`, `gaps_shape_is_points_by_obstacles`, `gaps_use_constant_velocity_prediction`, `gaps_wrap_across_start_line`, `lateral_accel_cost_zero_below_limit_and_quadratic_above`, `obs_inflate_extends_collision_box_and_default_is_unchanged`, `obstacle_cost_collision_far_and_near`, `obstacle_cost_sums_over_obstacles_and_handles_none`, `passed_obstacle_is_not_existing_collision`, `penalty_when_body_crosses_boundary_both_sides`, `shield_limits_speed_only_below_ttc_floor`, `side_pref_cost_active_only_ahead_within_window_and_not_passed`, `side_pref_cost_clips_target_to_local_bounds`, `side_pref_cost_uses_nearest_obstacle_target`, `side_target_is_the_wider_side_and_inside_bounds`, `smoothness_cost_counts_jump_from_previous_and_within_horizon`, `smoothness_cost_zero_for_constant_input_matching_previous`, `speed_cost_asymmetric_and_gain_defaults_unchanged`, `speed_cost_penalises_deviation_from_reference`, `speed_cost_penalises_lateral_acceleration_over_limit_only`, `tracking_cost_is_zero_on_path_and_grows_quadratically`, `ttc_cost_zero_above_threshold_and_increasing_below`, `ttc_infinite_when_not_closing_or_laterally_clear_or_behind`, `ttc_is_gap_over_closing_speed`, `ttc_takes_minimum_over_obstacles`, `zero_inside_margin_and_zero_when_just_touching_margin` |
| CommandEdges | 1 | `ZeroAccelerationSelectsAccelGain` |
| CommandReferenceSummary | 1 | `MaximumAbsoluteErrors` |
| Phase1/CommandReference | 10 | 메서드 `MatchesPython/` 뒤에 `acceleration_uses_accel_gain`, `braking_uses_brake_gain`, `command_is_clipped_to_zero_and_v_max`, `lowpass_alpha_one_is_identity_and_alpha_half_averages`, `mixed_clock_replay`, `new_command_does_not_act_during_previous_interval`, `observer_reaches_target_without_overshoot_after_long_interval`, `predict_state_zero_delay_returns_input_and_straight_motion_advances`, `turning_prediction_and_negative_delay`, `zero_acceleration_commands_current_speed` |
| MPPIInternal | 24 | `InitialStateAndExplorationDefault`, `Wrap`, `ReplayBypassesRngAndScaling`, `NoiseShapeAndZeroCandidate`, `KnotInterpolationAndScaling`, `PurePursuit`, `OffsetAndGroupPriority`, `SpeedProfile`, `SequentialFrenetHints`, `RolloutBranchPriority`, `SideMemoryFirstUnusedAndOrder`, `SideMemoryTTL`, `AssociationAndHysteresisBoundaries`, `DisappearanceAndPassedDistance`, `SideMemoryPythonSequence`, `StageComponentsAndGroupInput`, `TerminalOnlyScalesFinalTracking`, `SideMaskAndTrackingSubtraction`, `EmptySingleMultipleObstacles`, `SingletonAxes`, `NonfiniteValuesAndInactiveBranches`, `ClearStoredCandidates`, `ObstacleStoredCandidates`, `MaximumErrors` |
| StepVector | 3 | `Clear`, `Obstacle`, `Boundaries` |
| Step | 13 | `ShiftAndPreviousControl`, `ResultAndSeedReproducibility`, `ProfilingAndReplayDoNotChangeCommandsOrRng`, `CandidateOverlapAndClipping`, `FreshEscapesBraking`, `SingletonGroupAndMemory`, `ExtremeAndNonfiniteTotals`, `SteeringLimitsAndLateralAcceleration`, `OptionalPpAndOffset`, `ShieldAtActualFinalTtc`, `CurvatureAndObstacleFallback`, `SidePreferenceIntegration`, `RotatedEllipseSeam` |
| StepPlant | 8 | `Convergence`, `Boundary`, `Static0`, `Static1`, `Static2`, `Staggered`, `Wall`, `Moving` |
| Continuous | 2 | `MissingObservationsReleaseShieldAndExpireMemory`, `ThirtyCallbacks` |
| SharedHeaders | 1 | `IndependentConsumer` |

</details>

<a id="part-17"></a>

## 17. 성능 측정 결과와 한계

| 동일 측정 경계 | 평균 ms | p50 | p95 | p99 | 최대 |
|---|---:|---:|---:|---:|---:|
| 5-C1 완료 보고의 당시 기록 | 9.028 | 8.654 | 12.056 | 14.593 | 14.593 |
| 이번 fresh Release에서 재측정 | 11.188 | 10.925 | 15.549 | **24.445** | **24.445** |

컨테이너 x86_64, i7-1360P, K=1024/T=30, ST substeps=2. 동일 시험 코드가 입력과 재생 응답을 미리 준비해 30회 워밍업 후 30회씩 3개 시퀀스, 총 90개 일반 step 호출을 측정한다. nearest-rank에서 n=90의 p99가 최댓값이다. 고정 noise·그룹 응답 복사는 포함하고 JSON 파싱·비교·trace 복사, 운영 RNG·실제 그룹 계산, ROS 수신/발행은 제외한다. 이번 표본의 25 ms 초과는 0/90이지만 최대 여유는 약 0.56 ms다. 머신 부하·스케줄링을 통제하지 않아 이전 측정과의 차이를 코드 성능 회귀로 단정할 수 없다.

비용 후보는 코드로 좁힐 수 있다. `model.cpp::st_kernel`은 K×T×substeps 적분과 삼각함수, `mppi.cpp::frenet`은 K×T번 16점 탐색, `costs.cpp::obstacle_gaps/time_to_collision`은 [K,T,M] broadcast·임시 배열·마지막 축 reduction을 수행한다. `mppi_stage.cpp`는 여러 [K,T] 필드와 그룹 상대거리·목표 d, `run_step`은 후보별 비용·가중치 및 평균열 사본을 할당한다. 운영 RNG에는 K×knots×2 정규 난수와 보간 비용이 추가된다. profile은 켜졌을 때만 steady_clock과 map에 6개 구간·total을 기록한다. 이 수치는 구간별 우선 병목 순위를 실측한 결과가 아니다. 후속 운영 RNG 측정은 `/tmp/adp-rng-uV0e2W`, 실제 B를 포함한 세부 계측은 `/tmp/adp-detail-q5Rdq3`에 있다. A는 `f4b4e45`에서 `obstacle_gaps`의 [K,T] 경로에 시간별 장애물 예측 재사용을 적용했다. 당시 전후 측정의 요약 경로는 `/tmp/adp-gaps-Bp8axN/summary.csv`였다. 현재 남은 원시 CSV로 [반복별 요약](../step5-prep-20261201/gaps/summary.csv)을 별도 복원했다. ROS 전체 콜백 측정은 26절의 공동 작업이다.

<a id="part-18"></a>

## 18. 전체 코드 리뷰 결과

| 모듈 | 정확성 근거·품질 소견 |
|---|---|
| Track | 주기 spline 미지수 축소와 1·2차 미분, 주기 선형 보간, default candidate 사전 계산을 확인했다. 2개 waypoint 특례, 중복·부적절 sampling 거부와 tie 선취가 시험된다. 공용 Track DTO는 수동 조립이 가능하므로 배열 길이 보장은 생성 주체에 달려 있다. |
| Model | 축 검사와 크기 overflow guard, 후보별 초기화가 있다. `dx,dy,dpsi,drate,dbeta`를 계산한 뒤 적분한다. NumPy/Numba 공통 kernel과 고속 가속 상한 분모 차이를 유지한다. 입력 dt=0은 19절의 예외 차이가 있다. |
| Costs | broadcast·reduction을 공유하므로 15개 식이 대응된다. `wall_hit_cost`는 여유를 뺀 다음 margin과 비교하는 원래 순서를 보존한다. 빈 장애물의 +inf, 차선 뒤 상자의 TTC 배제, side target 선택 순서가 시험된다. 공개적으로 수정 가능한 Field 불변식은 그룹 접점에서 확인해야 한다. |
| Command | observer 상태와 목표 갱신 순서, gain=0 예외, lowpass 연산 순서, Model 재사용을 확인했다. `test_node_publish`는 Python 결합의 근거이고 C++ 노드 발행은 아직 미검증이다. |
| MPPI 내부/step | ops RNG와 fixed noise 분리, prev_u 갱신 전 smoothness, offset 최종 덮어쓰기, 후보 축 평균, 평균열 재채점, 관측마다 first-unused side 대응·TTL을 확인했다. nonfinite 총비용 시 NaN 가중치도 원본처럼 전파한다. 발행 전에 비유한 제어를 처리할 노드 정책은 필요하다. |
| 구조·검증 | core/계약/시험 의존성 분리가 잘 되어 있고 std::vector가 저장소를 소유한다. Phase 1 정상 입력에서 미초기화 사용이나 새 수치 불일치는 확인되지 않았다. 정적 검토·기존 Release 시험으로 UB 부재, 임의 입력 안전성, 장시간 누수 부재까지 판정할 수는 없다. |

<a id="part-19"></a>

## 19. 발견한 문제와 기술적 위험

**최초 리뷰 당시** Critical 0 · High 3 · Medium 5 · Low 2. 아래 ID 기준으로 센다. High는 5-C2 전에 다룰 통합 위험이다. M1·M2는 같은 입력을 두 구현에 실행해 확인한 동작 차이다. 나머지는 코드로 확인한 전제·시험 공백 또는 조건부 위험이다. 아래 표는 최초 발견 기록이다. 이후 H3는 응답을 읽기 전 shape·실제 원소 수 검증으로 닫았고, H1·H2의 A 구현과 회귀도 완료했다. M3의 부분 갱신 위험은 남아 있다. 최종 evaluator 예외 시에는 이미 u·prev_u까지 갱신될 수 있다.

| ID · 분류 | 파일·위치 및 조건 | 영향·검증 근거 | 권장 조치와 시점 |
|---|---|---|---|
| H1 수명·상태 위험 | `src/mppi.hpp::MPPI`의 const TrackGeometry&, `mppi_step.cpp:22 bind_group_planner`의 비소유 포인터. 생성 시 임시 트랙 전달, callback 중 소유자 이동·파괴 또는 경로 교체 | dangling 참조/포인터 가능. Python `node.py:139 waypoints_cb`는 vx 갱신 시 MPPI는 유지하고 track 교체 및 idx=None. 단순 MPPI 재생성은 u·prev_u·RNG 등을 초기화한다. 현재 시험은 고정 객체 수명으로 수행 | **5-C2 전** B 소유자·멤버 생성/파괴 순서·callback 직렬화와 stable address 결정. 트랙 갱신 후 유지할 상태, raw/그룹의 트랙 참조와 초기화 여부를 Python과 대조하는 통합 시험. 임시 인자 금지 또는 수명 명시 API 제안 |
| H2 공용 API 공백 | `include/mppi_racer/interfaces.hpp::Planner`에는 step만 존재. `node.py:185,243,278–280`은 idx·트랙 투영·speed_profile 사용. `src/command.hpp`는 내부 헤더 | public_consumer는 추상 계약을 컴파일할 수 있지만, public 헤더만으로 실제 planner 조립·모든 선택적 노드 후처리는 불가. 런타임 수치 결함과 별도인 통합 차단 요인 | **5-C2 전** 좁은 상태 조회/후처리 어댑터 또는 합의된 façade·factory를 설계. B가 A 내부 구조를 복사하거나 임의 include 경로를 추가하게 두지 않는다. |
| H3 그룹 반환 버퍼 위험 | `src/costs.hpp::Field`의 shape/values가 public. `mppi_stage.cpp:34–36 stage_costs`는 B 반환 shape만 확인 후 values[i]를 읽는다 | 올바르게 생성한 Field는 길이를 검사하지만 B evaluator가 이후 버퍼 길이를 바꾸면 shape가 같아도 범위 밖 접근 가능. 정상 재생 대역은 이 조건을 만들지 않는다. 정적 확인, 실제 B 장애 미관찰 | **실제 B 연결 전** shape와 실제 원소 수를 함께 검사하는 경계 제안, scalar와 [1,T]/[K,T] 오답 시험. 장기적으로 Field 불변식 캡슐화 |
| M1 확인된 예외 차이 | `mppi_step.cpp:113–116 run_step`와 Python `mppi.py::step`의 최종 speed 인덱싱. K=T=1, speed_step=2, 초기 u[0,1]=1.25 | 임시 빌드 프로브에서 Python은 IndexError 발생 시 idx=0, prev_u=[0,1.25]. C++는 진입 시 invalid_argument, idx 없음·prev_u.accel=0. 유효 인덱스 정상 경로는 통과. 예외 후 재시도 시 관찰 가능한 차이 | 설정 로드 시 양측이 보장할 인덱스 범위와 예외 후 상태를 명시하고 회귀 시험 추가. `docs/handover/README.md`의 speed_step 계약과 조율 |
| M2 확인된 예외 차이 | `src/model.cpp:35–49 st_kernel`, Python `model.py::_st_kernel`. dt=0, substeps=2, 조향 0·속도 2 | 현재 Numba fast는 ZeroDivisionError, C++ fast는 예외 없이 실제 조향 NaN 반환. 분모가 양수인 기본 모델에는 해당하지 않는다. 두 실행 경로에서 재현 | 구성 진입 시 유효 dt 계약 결정, fast/NumPy 별 비정상 입력 시험. 원본 동작을 바꾸는 공통 보정은 별도 승인 |
| M3 예외 후 재시도 위험 | `mppi_step.cpp::run_step`의 idx·그룹·warm shift·side 갱신과 최종 재평가. 외부 evaluator·NoiseSource가 도중 예외 | 같은 콜백의 무조건 재호출은 한 번 더 shift/기억 갱신, 또는 이미 갱신된 prev_u 사용 가능. 코드의 대입 순서 근거, 장애 빈도 미측정 | **노드 연결 전** 예외를 콜백 경계에서 처리하고 발행·재시도 정책 합의. 실패 주입 시험에서 다음 상태와 명령을 확인 |
| M4 가변 파라미터 위험 | `mppi.cpp:30–35 MPPI`에서 times를 생성하고 public params는 이후 변경 가능. `mppi_stage.cpp::gaps_for`는 저장 times 사용 | horizon을 유지한 채 dt만 바꾸면 rollout dt와 장애물 예측 시각이 달라질 수 있다. 고정 파라미터 회귀는 통과 | 동적 설정을 받기 전 params 불변 처리 또는 일관된 재구성 설계. 시간축 검증 |
| M5 비정상 입력의 정수·DTO 전제 | `costs.cpp:77–81 midpoint_index`의 raw % track.n, `track.cpp:122 sight_distance`의 DTO 배열 인덱싱. `mppi_step.cpp:113`의 int horizon+1 | 외부에서 빈 Track DTO로 상자를 평가하면 나머지 연산의 제수가 0, n과 배열 길이 불일치 시 범위 오류 가능. 극단적 INT_MAX horizon과 음수 speed_step에서 덧셈 표현 한계. DenseArray 곱 검사만으로 이 조건은 검증되지 않는다. 정상 TrackGeometry 생성 경로와 구분 | 외부 DTO·파라미터 인입 시 n>0·배열 길이·크기를 검증. 인덱스 계산은 넓은 타입으로. 제한값 합의 후 경계 시험 |
| L1 시험 식별력 | `test/step_test.cpp::SidePreferenceIntegration`에서 clip OFF/default margin과 clip ON/.6을 비교 | 두 요인이 달라져 cost 차이만으로 clip의 단독 기여를 분리하기 어렵다. 원본 통합 시험의 조건을 보존했고 순수 비용 시험은 별도 존재 | 동일 margin/noise에서 clip만 바꾸는 추가 사례와 active target 비교 권장 |
| L2 문서 불일치 | `mppi/phase2/README.md`의 “Y+clip” 표기와 실제 문자열, `docs/handover/phase2/PHASE2.md` | 해당 문자열에는 grp_clip=2가 없어 PHASE2.md 정의상 Y다. 실험 설정 이름만 복사하면 ON 결과 분류 오류 | Phase 2 착수 전에 명칭·실제 override를 함께 대조. 설정 수정은 이번 범위 밖 |

<a id="part-20"></a>

## 20. 해결한 문제 및 디버깅 이력

5-B 초기 검증에서는 그룹 대역이 B 함수 내부의 보간 호출까지 수집해 A 호출 순서와 어긋났다. 현 `tools/step_reference.py::record_plan`은 실제 Python plan 내부의 dref를 원래 함수로 복원하고 A 호출만 기록한다. 회전 타원의 seam 시험은 `seam_noise`를 고정하고 위치·회전 조합별 Python 값을 비교한다. 측면 clip 통합 시험은 원본의 좁은 경계와 파라미터 조합을 복원했다. 이는 당시 작업 보고의 경과이며 현재 확인 가능한 증거는 `9ee2c60`의 생성기·시험과 재실행 통과다. 5-C1은 `3a9ce7b`에서 공용 **시험용** 그룹 대역과 별도 oracle을 추가해 내부 상태의 재주입 없이 연속 회귀를 가능하게 했다. 이번 fresh build/CTest에는 실패나 수치 보정이 없었다.

<a id="part-21"></a>

## 21. A/B 통합 준비 상태

공용 계약은 `mppi_contract` INTERFACE 타깃이다. 상위 빌드에서 `add_subdirectory(<ADP>/c++1/cpp <binary-dir>)` 후 B의 그룹 구현은 `target_link_libraries(<b-target> PRIVATE mppi_contract)`, 실제 A 수치 구현을 호출하는 결선 타깃은 `mppi_core`를 링크한다. core가 계약을 PUBLIC으로 전달하며 Eigen은 PRIVATE다. GoogleTest·nlohmann/json·Python은 BUILD_TESTING 쪽이다. 패키지 설치/export 또는 ROS ament용 factory는 현재 CMake에 없다. 별도 소비자 프로젝트에서 BUILD_TESTING=OFF 구성을 선택할 수 있다.

노드는 `mppi_racer/runtime.hpp`를 포함한다. `make_planner`로 생성하고 `bind_group_planner`를 한 번 호출한다. `step`, `current_idx`, `speed_profile`, 읽기 전용 Track 및 `locate/project/s_diff`, SteeringObserver의 `estimate/command/target_angle`, `predict_state/lowpass/speed_command/costs::shield_command`를 사용한다.

B의 `adapter/group_evaluator.hpp`는 `costs.hpp`를 `mppi_racer/group_field.hpp`로, `adapter/escape_track.hpp`는 `track.hpp`를 `mppi_racer/track_geometry.hpp`로 교체한다. 임시 복사본에서 두 변경만으로 A의 공개 include 경로를 사용해 컴파일했다. B는 어댑터 타깃의 INTERFACE에서 A의 `src/`를 제거하고 내부 헤더를 사용하는 시험 타깃에만 PRIVATE로 지정한다.

<a id="part-22"></a>

## 22. B 노드 결선과 소유권

노드가 고정 주소의 TrackGeometry, B GroupPlanner, MPPI 순서로 생성하고 콜백 종료 후 역순으로 파괴한다. B 그룹은 `const Track&`를 보관하고 escape projector는 geometry를 참조 캡처한다. 둘 다 속도 배열의 원소 포인터를 캐시하지 않는다. B는 waypoint 적용 순서를 보장하고 적용 구간을 제어·tracked·raw 콜백과 직렬화한다. 속도 변경 후 이전 vx 원소 포인터와 iterator는 폐기한다.

<a id="part-23"></a>

## 23. 공동 인수시험과 남은 정책

그룹 기억과 raw 후보가 있는 상태에서 다음 순서로 확인한다.

1. **Waypoint** — B가 중복 끝점을 제거하고 좌표·폭·순서가 같은 경로인지 확인한다. `track.prepare_speed_profile(vx)`로 준비하고 직렬화 구간에서 `planner->apply_speed_profile(std::move(next))`가 성공하면 갱신 번호를 올린다. 실패 시 트랙·idx·번호는 유지한다. 성공 시 geometry와 Track 주소, u·prev_u·RNG·A 측면 기억·B 그룹 기억·bind 상태를 유지하고 idx만 비운다.
2. **제어** — 현재 위치에서 다시 투영하여 새 idx와 속도 프로파일을 사용한다. 그룹은 기존 bind로 호출하며, 빈 관측이면 기존 clear_memory 규칙을 따른다. 최종 발행 조향은 observer.command에 기록한다.
3. **Raw** — 다음 raw 콜백에서 갱신 번호 차이를 확인해 RawConfirmer를 재생성한다. 해당 센서 프레임을 한 번 update한 뒤 confirmed와 published를 병합한다.

A 단위 시험은 속도 적용·재투영을 확인했다. 위 세 ROS 콜백의 연속 검증, 경로 형상 변경, step 예외·비유한 제어 출력의 정지·복구 정책은 후속 작업이다.

<a id="part-24"></a>

## 24. A 독립 검증 및 후속 작업

| 독립 작업 | 다음 작업에서 남길 증거 |
|---|---|
| 실제 Berlin 트랙 검증 완료 | 제공된 IQP 입력에 대해 Phase 1/2 A 및 Python의 위치·곡률·투영·랩 경계·PP를 비교했다. [수치와 입력 지문](#step-5-prep) |
| 운영 RNG 벤치마크 완료 | Phase 1의 실제 B 측정·세부 계측 및 최적화 전후 비교 경로는 17절, 복원된 로그 요약은 [Step 5 준비 결과](#step-5-prep). 평가 PC에서의 전체 콜백 측정은 26절 |
| 메모리·수명 안정성 | 반복 생성/파괴·트랙 갱신·오류 반환을 별도 빌드에서 ASan/UBSan, peak RSS 및 장시간 할당으로 측정 |
| 독립 폐루프 | 기존 StepPlant에 더해 여러 reference 속도·관측 변화, 실제 lag·가속 제한, 운영 RNG 시나리오에서 이탈·정지·충돌 지표 기록 |
| Phase 2 A 독립 검증 완료 | OFF 기준 수집, 마진 이식, OFF·ON 비교와 회귀 결과는 25절 |

<a id="part-25"></a>

## 25. Phase 2 단계별 결과와 재현

| 단계 | 담당·상태 | 산출물 또는 인수 조건 |
|---|---|---|
| 1. Phase 1 OFF 기준 고정 | A 완료 | 6절의 고정 A/B를 빌드해 같은 입력으로 두 번 수집. 기준 payload와 수집·비교 도구는 `/tmp/adp-off-eNM27s` |
| 2. 적응형 횡 마진 이식 | A 구현 완료 (`80ad37c`) | `MPPIParams` 기본값은 `margin_squeeze=0`, `squeeze_floor_d=0.10`, `squeeze_slack=0.04`. ON에서만 생성자가 `0 < squeeze_floor_d <= obs_margin_d` 검사 |
| 3. A 단독 검증 | 완료 | 아래 OFF·ON 비교 및 16절의 Fresh Release 회귀 |
| 4. B 그룹 개선 결선 | 공동 수치 검증 PASS | 실제 A/B 결선의 OFF 바이트, Y/Y+clip Python 차등, 최종 재평가 TTC, 측면 기억 및 ROS OFF/Y smoke. [4단계 결과](#step-4) |
| 5. Berlin 평가 | 사전 준비 완료 · 주행 BLOCKED | 세 군의 설정·배치표 준비. 실제 폐루프 및 ROS 40 Hz 달성 여부는 미측정. [착수 조건](#step-5-prep) |

### 1–3단계 당시 A 독립 검증 (Phase 1 B 결선)

**OFF.** `collect.py`로 새 출력에 수집하고 `compare.py`로 기준의 스키마와 실제 payload를 비교했다. A-replay와 actual-B 각각 clear 1, obstacle 1, 같은 플래너를 유지한 continuous 30프레임이다. A-replay 3,305필드와 actual-B 3,401필드를 합친 **64프레임·6,706필드·242,016,284바이트가 전부 일치**했다. 후보 TTC 배열과 반환 `min_ttc`를 포함한다. 프레임 이름·스키마·payload의 SHA-256은 `d816f04a5c0a63d168478b2474bcbfd910b9f24eb2692d9b2d5c0d70fda1b62a`다. 동결 JSON 3개와 생성한 참조 파일 3개도 기준 해시와 일치했다.

**ON.** `MPPI::obstacle_margins`는 `side_room`에서 얻은 각 통로에 `clip(room - 2*half_width - squeeze_slack, squeeze_floor_d, obs_margin_d)`를 적용한다. `costs::sample_margins`는 후보 d가 장애물 중심보다 작으면 오른쪽, 등호부터 왼쪽 값을 고른다. `costs::side_targets`는 선택한 방향의 마진을 사용한다. `side_keep`에서는 기억된 장애물·방향으로 목표를 계산한다.

`mppi/phase2` Python과 C++에 같은 상태·관측·조향·시각·고정 noise를 주었다(`K=8`, `T=4`, noise seed 2026, `grp_plan=0`). 충분한 여유, 왼쪽 통로, 오른쪽 통로, slack 0.04와 0.12에서의 하한, 빈 관측, 관측 소실까지의 측면 기억을 시험했다. 비대칭 통로에서 중심의 1 ULP 직전·등호·직후는 오른쪽·왼쪽·왼쪽이었고, 기억 시험에서는 통로 여유가 역전되고 관측이 사라진 뒤에도 방향 +1과 목표 0.965 m가 유지됐다.

7개 시나리오·9콜백에서 좌우·후보 마진, 근접 비용, 측면 목표, stage 비용, 고정 noise step의 제어·궤적·TTC·shield를 대조했다. 261필드·3,046개 스칼라의 유한값 최대 절대 오차는 모든 사례에서 0이었다. 13절 허용식을 적용했고 최초 불일치는 없었다. 동일 후보 궤적에서 ON/OFF의 충돌 판정, TTC, 경계 비용과 벽 접촉 비용도 양 언어에서 각각 일치했다.

**재현.** WSL에서 아래 명령을 실행하면 컨테이너에 새 임시 디렉터리를 만들고 Release 빌드부터 다시 수행한다. 검증 당시 A 작업 트리와 위 두 임시 경로가 필요하다. A core 9개 소스는 `-std=c++17`, B 그룹 소스는 `-std=gnu++17`이며 양쪽 모두 `-O3 -DNDEBUG -fno-fast-math -ffp-contract=off`를 확인했다.

```bash
docker exec -u misys adp_cpp_dev bash /tmp/adp-phase2verify-Fvn0se/reproduce.sh
```

결과 경로는 `/tmp/adp-phase2verify-Fvn0se`다. 기존 컨테이너에서 `off-result.txt`, `on-result.txt`, `audit.log`, `a.log`, `b.log`를 읽을 수 있다. ON 재현 입력은 `on-input.json`, 양쪽 출력은 `python.json`과 `cpp.json`이다. 기존 컨테이너의 같은 경로 아래 `candidate/`에 새 OFF payload가 있다.

<a id="step-4"></a>

### 4단계 공동 검증과 재현

| 검증 | A 환경의 독립 실행 결과 |
|---|---|
| 공식 OFF | 보존 Phase 1 기준 대 fresh Phase 1, 기준 대 fresh Phase 2, 두 fresh 결선 간 비교에서 각각 64프레임·6,706필드·242,016,284바이트 동일. A-replay와 actual-B가 각각 32프레임이다. |
| B OFF와 교차 대조 | 기존 grp_plan·grp_clearance를 유지해 39콜백의 명명된 필드 요소 3,827,282개가 uint64 동일. 시나리오별 전체 .bin SHA도 일치했다. A/B 양식 간에는 실제 B를 쓴 공통 32콜백에서 각 결선의 3,770,931개 요소가 일치했다. |
| 실제 Y/Y+clip | 그룹 응답 재생 없이 Python과 C++가 각각 동일 planner를 유지했다. clear 1, obstacle 1, continuous 30, narrow 7콜백씩 모두 통과했다. 모드별 유한 최대오차는 continuous의 totals에서 9.094947017729282e-13이다. B 기존 보고와 최대오차가 다른 원인은 미확인이다. Y의 pair_w=0.0과 B.Phase2Parity의 pair_w=8.0 시험은 별개다. |
| 비유한값 비교 | 원본 phase2_joint.py는 기준이 +∞일 때 유한값이나 −∞도 허용할 수 있었다. strict.py는 유한 쌍만 기존 허용식에 넣고 ±∞는 부호 일치, 이산 필드는 정확 일치를 요구한다. 이번 필드에는 NaN을 허용하지 않는다. 경계 시험과 저장 trace 12쌍을 통과했다. |
| TTC·기억 | 실제 최종 비용 함수의 [1,T] 반환 배열과 Python 배열을 관찰했다. 각 모드에서 1,170개 중 유한 355개 최대오차 0, +∞ 815개 일치. 최솟값도 반환 min_ttc와 같았다. 별도 side_keep=1 입력은 Y/Y+clip 각 10콜백에서 그룹 기억 삭제와 측면 기억 TTL 만료까지 일치했다. |
| ROS | fresh colcon과 격리 OFF/Y smoke에서 /drive 161/163개를 수신했다. 파라미터 타입·값과 실제 코어 객체 전달을 별도로 확인했다. H3 정지 래치 15조합은 ControlCore 수준이다. |

WSL 증거는 `/home/leejuwhan/shared_dir/adp-joint-20261201/evidence`에 있다. 보존된 로그·payload는 다음 두 명령으로 읽기 전용 검사할 수 있다. A 환경에서 544개 payload·도구 및 41개 로그·결과의 해시를 재확인했다. [검증 보고 및 감사](../joint-verification-20261201/REPORT.md) · [담당 B 전달문](../joint-verification-20261201/HANDOFF_TO_B.md)

```bash
cd /home/leejuwhan/shared_dir/adp-joint-20261201/evidence
sha256sum --quiet -c payloads.sha256 && sha256sum --quiet -c logs.sha256
```

전체 결선을 다시 실행해야 할 때는 WSL에서 다음 명령을 사용한다. `reproduction-01`은 아직 존재하지 않는 출력 이름이어야 한다. `adp_cpp_dev`의 misys 사용자, 두 bind mount, shared_dir의 고정 worktree a1/b1/a2/b2, 보존 공식 기준 사본, 기존 컴파일러·Python 의존성 및 ROS overlay가 필요하다. [전체 재현 스크립트](../joint-verification-20261201/run.sh)

```bash
docker exec -u misys \
  -e REF=/home/misys/shared_dir/adp-joint-20261201/evidence/official-reference \
  adp_cpp_dev bash /home/misys/ADP/joint-verification-20261201/run.sh \
  /home/misys/shared_dir/adp-joint-20261201/reproduction-01
```

<a id="step-5-prep"></a>

### Step 5-1~5-3 · Berlin 사전 검증과 주행 착수 조건

이주환이 제공한 `C:\Users\leejuwhan\Downloads\berlin-map\berlin`을 사용했다. 보존 위치는 WSL `/home/leejuwhan/shared_dir/adp-step5-prep-20261201/berlin`, 컨테이너에서는 `/home/misys/shared_dir/adp-step5-prep-20261201/berlin`이다. 배포 권한 확인 전에는 지문과 외부 경로를 공유한다.

| 파일 | SHA-256 |
|---|---|
| berlin.png | `602a42492f89f615a07b8cb3e1c53fedafacc891d6ee7579f08591ac1e415996` |
| berlin.yaml | `abaac583c0936cfe65ccfb2b59622fee52303bf77bfd142b14168dada3114f98` |
| global_waypoints.json | `54383bafeb40ead8dd615671c55285b1dac8821408734181805dcca76b2122ec` |
| speed_scaling.yaml | `cbd5d487c49a14b62c7989227e915f1fe4bcb5d9383b058f39cd2de1acf817d8` |

- **기하 PASS.** IQP 489행에서 닫힘 중복을 제거한 유효 waypoint 488개, 길이 48.783921070650806 m. Python과 두 고정 A에서 투영 1,955점, spline 491점, PP 91상태×30스텝을 대조했다. 최초 불일치는 없고 곡률 최대 절대오차 5.5511e−17, 나머지 비교 필드는 0이다. 두 C++ 출력은 각 495,657 B로 SHA-256 `b6c33a725093bf3e822dbbbe8ed0b8a90afe7b2e33fe86c346d6aceeb5327728`까지 같다. 실제 Berlin hairpin 시험은 PASS, 역사적 `merge/pkg_h4_merge/mppi_racer/group_plan.py` 원본 부재로 old-merge 시험은 SKIP이다. [필드별 결과](../step5-prep-20261201/geometry-results.json)
- **BASE/OFF/Y.** Phase 1 기본·BASE 노드에서 129개, Phase 2 기본·OFF·Y에서 135개의 ROS 파라미터를 확인했다. K=1024, T=30, 목표 40 Hz. 세 군의 seed·초기조건·관측 설정을 짝지어 비교할 계획이다. [전체 설정](../step5-prep-20261201/configs/parameters.csv)
- **과거 성능.** callbacks 24개·spans 12개에서 132행을 복원했다. 100회 warmup 이후 plain 1,000회 또는 split 400회씩 반복별 집계한 steady-clock ms다. 17절의 90회 replay p99 24.445 ms는 다른 측정이다. Berlin 폐루프와 ROS 전체 40 Hz 측정은 0회다. [복원표](../step5-prep-20261201/gaps/summary.csv)
- **착수 BLOCKED.** PF 선택 상태에서도 Gym의 GT vx/vy와 시뮬레이터 yaw/yaw rate가 EKF를 거쳐 제어·PF에 들어간다. 검출기의 map←scan TF에도 Gym 실제 위치 경로가 있다. 평가용 noisy odom·IMU, PF 기반 검출 TF 및 단일 authority를 상태 추정·Perception 담당자와 확인한다. B의 최종 결선 SHA, 전체 노드 차등·실제 ROS H3 정지·reset/escape·장시간 센서 부하 인수를 기다린다. 5개 요청 40개 랩 배치 중 5개가 4개로 끝났으므로 실제 수와 후보 ID를 짝별로 기록하고 채점 방식을 합의한다. 그 뒤 예비 3군부터 시작한다. [감사 및 실행 계획](../step5-prep-20261201/AUDIT.md) · [담당자 전달문](../step5-prep-20261201/HANDOFF.md)

<a id="part-26"></a>

## 26. 최종 성능 검증 계획

같은 CPU·Release flags·샘플 수·모델·장애물 수·스레드 설정·시계를 기록한다. (1) 고정 noise와 그룹 재생, (2) 운영 RNG, (3) 실제 B의 plan/dref, (4) ROS 관측 수신·raw·예측·step·후처리·publish까지 순차 측정한다. 준비/초기화와 steady state를 나누고 충분한 콜백의 p50/p95/p99/max·25 ms 초과 횟수와 비율, 연속 초과 길이를 보고한다. 부하·지터·프로파일 유무를 남긴다. 과부하 샘플도 포함한다. 단계별 시간·할당 실측 후에만 최적화 대상을 정하고 수치 회귀를 재실행한다. 5-C1의 90회만으로 합격 판정을 내리지 않는다.

<a id="part-27"></a>

## 27. EL 프로젝트 평가 및 제출 제약

저장소의 2026-11-23 공지 정리 기준이다. 이후 변경 여부·개별 슬롯은 팀에서 최신 강의 공지를 확인한다. 제출은 12/14 23:59 문화관 408호 팀 PC 설치, 평가 12/16 10:00–20:00 전원 참석이다. Berlin 비공개 공통 seed, 장애물 1/3/5개 각 1회, 동일 알고리즘과 파라미터, 각 3분 또는 10랩이다. 연속 무충돌 랩 수와 best lap의 조건별 6개 순위 합을 쓴다. 후진 불가, 충돌 후 정지 조건을 따른다. 센서 노이즈·PF 측위 조건에서 주행 중 GT 사용은 감점이고 좌표·인덱스 하드코딩, 근거 없는 MUX도 감점이다. Gym·race manager 내부 수정 금지. 팀 정량 25점, 개인 정성 25점, 상호평가 최대 10점 감점이다.

팀 PC의 `misys:final_demo`, `/home/misys`의 최종 README(레이스 스택 사용법·변경 사항들·내부 조사가 요구되는 파일들·자체 평가 결과), `install_final_demo.sh`, `git_commit_history.txt`(git log --stat, 대상 .git 포함), obs1/3/5 최고 결과 영상 `final_demo.mp4`, 발표 PDF 최소 20매와 페이지별 발표자·스크립트가 필요하다. 자체 best lap은 highest lap count를 낸 run의 값으로 기록한다. 설치 스크립트·그대로 재현 가능한 실행 명령, 개인 명의의 실질 기여 이력이 평가 대상이다. 이 문서는 개발 인수인계용이며 제출 이미지 제작·제출물 검수는 별도다. [평가 공지 원문 정리](../docs/2026-11-23-final-eval-notice.md)

<a id="part-28"></a>

## 28. 개발 환경 종료 및 재개

문서·순수 수치 작업만 마쳤으면 컨테이너 셸에서 `exit`한다. 이번 검토에서는 ROS 주행 프로세스를 띄우지 않았고 컨테이너는 실행 상태로 두었다. 전용 컨테이너를 완전히 멈출 때는 동료 작업 종료를 확인한 후 WSL에서 `docker stop adp_cpp_dev`. 재개 시 `docker inspect --format '{{.State.Status}}' adp_cpp_dev`를 확인하고 정지 상태라면 `docker start adp_cpp_dev` 후 4절 명령으로 들어간다. 마운트 저장소와 컨테이너 임시 빌드를 구분한다. 삭제·재생성 후 tmp 로그의 영속성은 기대하지 않는다.

ROS 패키지가 필요한 셸에서만 다음 순서로 읽는다.

```bash
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
ros2 pkg prefix stack_master
ros2 pkg prefix f110_msgs
```

`sim_kit/INSTALL.md`에는 패치·launch·overlay 준비와 시뮬 종료 절차가 있다. 이번 회귀에는 해당 설치나 스택 수정이 필요 없었다. 재개할 때 git status와 branch/HEAD를 먼저 확인하고 작업 중인 변경을 보존한다.

<a id="part-29"></a>

## 29. 남은 작업 우선순위

- [x] **A** H3 검증과 H2 공개 API·H1 동일 경로 속도 갱신 커밋. Fresh Release 173/173.
- [x] **A/B** 실제 B 그룹 단일 스텝·30콜백 시험 재실행, 2/2 통과.
- [ ] **P0 B/공동** 결선된 노드에서 23절 waypoint·제어·raw 콜백 시퀀스와 전체 Python/C++ 최종 명령을 대조하고, 실제 ROS H3 정지 발행 및 reset·escape 경계를 인수한다.
- [ ] **P1 B/공동** raw 후보 병합과 TTL·정지 해소·shield 해제·observer publish·stale pose·clock jitter 및 ROS 최종 명령 비교.
- [ ] **P1 A** 예외와 동적 설정 계약 결정, 검토 ID별 회귀 설계. 장시간 메모리 측정. Berlin 트랙 기하는 [독립 검증 완료](#step-5-prep).
- [ ] **P1 공동** 평가 환경 전체 콜백 지연 측정 및 실제 주행. 5-C1 통과를 완료 근거로 대체하지 않는다.
- [x] **A** Phase 2 1–3단계 완료. 기준선 고정, 기본 OFF 이식, OFF 바이트 동일성·ON Python 동등성·전체 회귀 확인.
- [x] **공동** 4단계 고정 A/B Release, OFF, Y/Y+clip 실제 그룹 연속 차등과 ROS 기본 smoke 완료.
- [ ] **공동** 전체 노드 동등성·오류 정지·복구 정책과 장시간 센서 부하에서의 콜백 지연을 확인하고 평가용 센서·TF 경로와 배치 미달 처리 기준을 합의한 뒤 예비 주행에 착수한다. 최종 이미지와 제출물 재현은 후속 작업이다.

<a id="part-30"></a>

## 30. 새로운 ChatGPT/Codex 세션용 재개 프롬프트

> 6절의 고정 결선과 25절의 Step 4 결과와 [Step 5 준비 감사](../step5-prep-20261201/AUDIT.md)를 기준으로 재개하라. 공동 수치 검증은 완료됐다. 23·26·29절에서 전체 ROS 노드 차등, 실제 H3 정지 발행, reset·escape와 장시간 센서 부하의 인수 현황을 확인하라. Berlin 공동 평가는 해당 근거와 평가 조건을 합의한 뒤 시작한다. Python 원본·동결 벡터·기존 증거·사용자 파일을 보존하고 staging·commit·push는 이주환이 수행한다.
