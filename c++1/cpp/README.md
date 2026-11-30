# CPU MPPI Phase 1 기반

기준 커밋은 `e2f7cdba51563c6039d60d5ce6d1c95d1143c477`이다. 수치 기준은
[Phase 1 dataclass](../python_reference/mppi_racer/mppi.py)이며 A/B 접점의 출처는
[인터페이스 문서](../../docs/handover/phase2/INTERFACE.md)다.

## 담당 B용 공용 헤더 (협의 전 제안)

네임스페이스는 `mppi_racer`다. 아래 세 파일만 같은 디렉터리 구조로 공유한다.

| 헤더 | INTERFACE.md 대응 및 사용 계약 | 의존성 |
|---|---|---|
| include/mppi_racer/types.hpp | State, Obstacle, GroupPlan, Track, MPPIResult 필드를 같은 이름으로 제공한다. Control은 조향·가속 한 쌍이다. Array는 double 벡터, Trajectory의 행은 x/y/yaw/v 순서의 4성분 배열이다. | C++17 표준 array, vector |
| include/mppi_racer/params.hpp | MPPIParams의 Phase 1 필드 83개. Python float는 double, int 모드는 int다. ROS 노드 override는 호출자 영역이다. | 외부 의존성 없음 |
| include/mppi_racer/interfaces.hpp | 상태 객체의 step을 Planner 추상 메서드로 표현한다. GroupPlanner.plan은 결과가 없으면 nullopt, clear_memory는 Python에서 mem을 비우는 호출에 대응한다. Profile은 구간명별 ms다. | types.hpp 및 표준 map, optional, string |

B는 GroupPlanner를 상속해 plan과 clear_memory를 선언할 수 있다. A의 step 호출자는
Planner&를 받는다. 장애물은 [s_start,s_end,d_lo,d_hi,vs,vd] 순서다. s는 진행 방향 m,
+d는 왼쪽, 속도는 m/s다. 그룹 knots_s는 차 기준 상대 s, sides는 +1 왼쪽과 -1 오른쪽이다.
A는 성공한 계획에 car_s를 기록한다. traj는 [T+1,4], steer_plan은 [T]이며 speed는
내부 shield 적용 후 값이다. 읽기 전용 참조 인자의 수명은 각 호출 동안 보장하는 안이다.

**추가 합의 사항**은 객체 생성·소유·트랙 교체 시 기억 초기화, clear_memory 호출 시점,
dref_profile의 제공 주체와 보간 API, profile 표현 및 ABI/배포 버전이다.
이 단계에서 Planner와 GroupPlanner는 추상 타입이다.

CMake에서 이 프로젝트를 add_subdirectory한 뒤 B 타깃에는 mppi_contract를 연결한다.
헤더만 전달받은 경우 다음과 같이 독립 컴파일할 수 있다(현재 디렉터리는 cpp).

```sh
g++ -std=c++17 -Iinclude -fsyntax-only test/public_consumer.cpp
```

## A 내부 및 검증

src/는 공용 include 경로에 노출되지 않는다. DenseArray는 고정 rank와 동적 extent를
보유하는 C-order 배열이다. NoiseSource는 매 호출의 [K,T,2] 최종 잡음을 제공한다.
샘플링 완료 지점에 주입하고 replay에서는 스케일·보간·RNG 소비가 추가되지 않아야 한다.
Clock은 monotonic 초를 반환한다. 둘 다 후속 MPPI가 사용할 호출 계약이다.

test/vector_io는 벡터 파일 로딩, 빈 축을 포함한 형상 검사, 숫자/비유한 토큰 해석과
재귀 비교를 담당한다. JSON의 빈 배열 이후 축은 필드의 기대 형상으로 해석한다.
정수·bool·구조는 정확 비교하고 유한 실수는 기준값 r에 대해
abs(actual-r) <= 1e-12 + 1e-9*abs(r)를 적용한다. JSON의 정수형 기대값은
인덱스 등 이산 필드로 취급하므로 실수 필드의 합성 fixture는 실수로 직렬화한다.
비교기는 최초 불일치 경로에서 실패한다. 데이터는 저장소의 기존 벡터를 직접 읽는다.

컨테이너 /home/misys/ADP/c++1/cpp에서 다음을 실행한다.

```sh
build_dir=$(mktemp -d /tmp/adp-foundation-XXXXXX)
cmake -S . -B "$build_dir" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=g++
cmake --build "$build_dir" --parallel 2
ctest --test-dir "$build_dir" --output-on-failure
```

기본값 테스트는 원본 Python 파일을 AST로 읽어 빌드 디렉터리에 검사용 C++를 생성한다.
GoogleTest·nlohmann/json·Python 인터프리터는 BUILD_TESTING에서만 필요하다.
Eigen은 수치 타깃의 비공개 의존성이며 행 우선 Map을 테스트한다.

## Phase 1 Track

A 내부의 `src/track.hpp`에서 TrackGeometry가 공용 Track 데이터와 투영 인덱스 표를
소유한다. `data()` 참조의 수명은 TrackGeometry 인스턴스와 같다.

| Python 함수 | C++ 구현 및 연산 방식 |
|---|---|
| Track.__init__, interp | TrackGeometry 생성자가 마지막→첫 점까지의 현 길이를 누적하고 nearest-even으로 점 수를 구한다. 끝점을 제외한 격자에서 속도·폭을 선형 보간한다. 중복점은 예외 처리한다. |
| CubicSpline(periodic) | PeriodicSpline이 절점의 1계 도함수를 미지수로 한 주기 선형계에서 마지막 미지수를 소거한다. 삼중 대각 계를 x·y와 보정열에 대해 선형 시간에 풀고 주기 Hermite 다항식으로 위치·도함수를 계산한다. 독립점 2개인 경우에는 SciPy의 별도 식을 사용한다. psi는 atan2, 곡률은 두 도함수의 외적을 접선 길이의 세제곱으로 나눈 값이다. |
| locate, project | locate는 전체 검색, project는 [-3,+12] 후보 캐시 또는 지정 창 검색이다. 후보 순서와 엄격한 거리 감소 비교로 동점을 처리한다. 스칼라 결과는 idx,s,d이며 배열 입력은 같은 rank에서 단일 길이 축을 broadcast한다. |
| s_diff | 양의 모듈러로 [-L/2,L/2)를 계산한다. 스칼라와 배열 입력을 제공한다. |
| _segments_cross, sight_distance | 스칼라 외적으로 분모 임계값과 닫힌 구간 교차를 판정한다. 선분 목록에 대한 bool 배열도 제공한다. 시야는 같은 순서의 좌우 경계 선분을 순회하며 첫 교차에서 중단한다. |

테스트 빌드는 설치된 NumPy·SciPy와 Phase 1 Python 원본을 사용해
`tools/track_reference.py`로 빌드 디렉터리에 track_reference.json을 생성한다.
기존 handover 벡터와 독립적이다. Release 빌드 후 최대 성분별 절대오차는 다음으로 재현한다.

```sh
"$build_dir/track_tests" --gtest_filter=TrackOracle.SplineAndResampledFields
```

## Phase 1 Model

A 내부의 `src/model.hpp`는 State와 C-order DenseArray를 사용한다. 모든 실수는 double이며
후보마다 초기 상태를 복제한다. controls는 [K,T,2], traj는 초기 상태를 포함한
[K,T+1,4], steer는 각 제어 스텝 마지막 실제 조향각 [K,T]다.

| Python | C++ 대응 및 동작 |
|---|---|
| rollout_with_steering_lag | 목표 조향각과 시간별 조향 변화량을 제한한 뒤 이전 속도·yaw로 위치를 적분한다. understeer 보정은 yaw에 적용한다. |
| rollout | 조향률을 양의 무한대로 지정하고 궤적만 반환한다. |
| ST_PARAMS | STParams에 열 개 물성의 원본 이름과 double 기본값을 보관한다. 호출자가 일부 필드를 덮어쓸 수 있다. |
| rollout_st, rollout_st_fast | substeps 기본값은 각각 1, 2다. 생략된 초기 yaw rate와 beta만 운동학 정상상태 식으로 계산한다. |
| _st_kernel | 내부 st_kernel이 후보별 상태와 조향, yaw rate, beta를 유지한다. 서브스텝 시작 속도에서 v >= 0.5와 v > v_switch를 각각 판정한다. 이전 상태에서 도함수를 계산한 뒤 Euler 갱신과 각도·속도 제한을 수행한다. 양의 가속 제한 분모는 NumPy의 max(v,1e-3)와 Numba의 v를 구분한다. |

테스트 빌드는 tools/model_reference.py로 원본 test_model.py의 실제 모델 호출과 추가
경계 사례를 기록한다. model_reference.json과 Numba 캐시는 빌드 디렉터리에 생성된다.
실행 시 사용한 fast 참조 방식은 JSON 메타데이터와 오차 요약에 남는다.
기준 데이터 생성에는 Python의 NumPy와 pytest가 필요하다. Numba가 있으면 원본 JIT을
실행하고, 없는 환경에서는 원본 스칼라 커널 본체를 Python에서 평가한다.
기본 검증 단위는 각 후보의 매 시간 스텝이며 서브스텝 전환 사례에서는 동일 입력을
서브스텝 주기로 펼쳐 각 분기도 검증한다. 최대 절대오차는 다음으로 확인한다.

```sh
"$build_dir/model_tests" --gtest_filter=Model.ErrorSummary
```

## Phase 1 Costs

A 내부의 `src/costs.hpp`에서 Python 함수와 같은 이름으로 비용을 호출한다.
`Field`는 공용 Array(double 벡터)에 C-order 형상을 붙인 값 타입이다. 빈 형상은 스칼라이고
[K,T,0]은 마지막 축 길이가 0인 배열이다. 원소별 연산은 오른쪽 축부터 크기를 맞춘 뒤
크기가 1인 축에서 같은 원소를 읽는다. smoothness_cost는 Model과 같은 ModelBatch를 받는다.

| 함수 | 연산과 경계 |
|---|---|
| tracking_cost, speed_cost | 횡·헤딩 오차 제곱합, 기준속도 오차 및 트랙 곡률 횡가속 초과분. 목표보다 느린 경우에만 선택적 미달 가중치 적용 |
| lateral_accel_cost | 실제 조향각의 tan과 차량 휠베이스로 횡가속 계산 |
| bounds_cost, wall_hit_cost | 좌우 초과분 합의 제곱, 또는 원본 순서로 계산한 초과분이 margin보다 클 때의 고정 비용 |
| obstacle_gaps | 장애물 순서대로 vs·t 및 vd·t 예측. 종방향 앞·뒤는 TrackGeometry::s_diff, 횡방향은 두 가장자리 중 큰 간격 사용 |
| obstacle_cost, time_to_collision, ttc_cost | 장애물 축에서 비용 합 또는 TTC 최솟값. 빈 축은 각각 0과 +inf. 현재 종방향 양끝 겹침은 등호 포함, 횡 겹침은 엄격한 음수. 유효 접근은 ahead>0, gap_d<0, closing>1e-3 |
| smoothness_cost | 각 후보의 첫 차분에 prev_u, 이후에는 직전 제어를 사용해 시간축 합산 |
| shield_speed, shield_command | TTC<floor일 때만 속도 제한. fix 활성 및 v<safe일 때 계획 속도를 고려 |
| side_room, side_targets | 장애물 중심의 nearest-even 인덱스에서 양측 여유 계산. 좌우 동점은 왼쪽. 선택적 sign과 목표 clip 처리 |
| side_pref_cost | ahead<window 및 behind<0인 장애물 중 첫 최솟값을 선택. 비용과 유한성 마스크를 각각 반환. 빈 장애물 argmin은 호출자 가드가 필요 |

`tools/costs_reference.py`는 원본 시험의 직접 호출 입력·출력과 경계 사례를 빌드 디렉터리에
기록한다. `costs_tests --gtest_filter=CostVectors.ErrorSummary`는 원소별 최대 절대오차를
표시한다. clear/obstacle은 저장된 후보와 평균 제어열로 C++ Model·Track을 실행해 검사하며,
그룹의 목표 d만 Python GroupPlanner에서 준비한다. boundaries는 shield 임계값 3건을 사용한다.

다음 test_side_pref.py 시험은 실제 MPPI.step·측면 기억이 구현된 다음 연결한다.

- test_option_off_and_no_obstacles_is_identical_to_baseline
- test_option_off_with_obstacle_is_identical_to_baseline
- test_option_on_changes_cost_when_obstacle_is_near
- test_side_keep_off_is_identical_to_step1
- test_side_keep_remembers_side_after_obstacle_disappears_then_expires
- test_side_keep_hysteresis_keeps_side_unless_other_side_much_wider
- test_side_pref_clip_off_is_identical_and_on_changes_cost_in_narrow_bounds

## Phase 1 Command

A 내부의 `src/command.hpp`에서 SteeringObserver는 rate, angle, target, 선택적 time을
인스턴스에 보존한다. now의 단위는 초다. command(target, now)는 이전 목표로 해당 시각까지
estimate한 뒤 목표를 교체한다. 같은 시각 또는 과거 시각이면 이동량은 0이고 time은 입력한
시각이 된다. speed_command는 accel >= 0에서 가속 gain을 사용하며, lowpass는
prev + alpha * (next - prev) 순서를 유지한다. predict_state는 delay <= 0에서 State 값과
추정각을 그대로 반환하고 양수에서는 기존 조향 지연 모델을 한 번 호출한다.

담당 B 통합 시 관측기 소유·재초기화 시점과 publish/control에서 사용하는 동일한 단조 시계의
전달 방식을 합의한다. ROS 발행 시 비상정지 명령도 관측기에 전달하는 검사는
`python_reference/test/test_node_publish.py::test_emergency_stop_updates_observer_command`에 대응한다.
고정 시각 재생 및 함수별 오차는 빌드 디렉터리의 command_tests에서
`--gtest_filter=CommandReferenceSummary.MaximumAbsoluteErrors`로 확인할 수 있다.

## Phase 1 MPPI 내부 함수

A 내부의 `src/mppi.hpp`에서 MPPI는 기존 TrackGeometry를 참조한다. 트랙 수명은 MPPI보다
길어야 한다. u[T,2], prev_u, idx, obstacle mode, times=(1..T)*dt와 측면 장애물 기억은
객체에 저장한다. side_memory의 관측값·부호·마지막 시각이 유일한 기억 원본이며
단계 비용에서 필요한 관측 배열과 부호를 이 순서대로 읽는다. Clock 기본값은 steady_clock 초다.

| Python 함수 | C++ 내부 메서드와 범위 |
|---|---|
| _wrap_angle, __init__ | wrap_angle 및 MPPI 생성자. [-π,π) wrap, Phase 1 파라미터와 탐색 비율 검증 |
| _sample_noise | sample_noise. 일반 경로는 mt19937_64와 normal_distribution<double>로 후보·매듭·채널 순서로 뽑는다. 채널 스케일, 끝점 포함 선형 보간, 첫 후보 0을 적용한다. NoiseSource 경로는 반환 경계에서 형상만 검사하고 RNG·스케일·보간을 건너뛴다. NumPy와 동일 seed 수열 호환은 계약에 포함되지 않는다. |
| pp_steering_plan, speed_profile | 목표 조향열은 고정 속도 PP와 매 스텝 조향 지연 모델·재투영으로 구성한다. dref는 상수 offset보다 우선한다. 속도 상한은 포함된 마지막 조회 지점까지 곡률과 감속 가능 거리를 비교한다. |
| _frenet, _rollout | frenet은 각 후보의 이전 힌트를 계승한다. rollout은 장애물용 운동학 → ST → 일반 운동학 순서로 기존 Model에 연결한다. |
| _update_side_memory | update_side_memory는 기존 기록 중 첫 미사용 연결을 선택하고, 히스테리시스·TTL·랩 상대거리에 따른 통과 조건을 적용한다. |
| _stage_costs | stage_costs는 후보별 [K,T] 비용과 TTC를 반환한다. StageTrace를 지정하면 각 항과 side 활성 마스크도 검사할 수 있다. terminal은 마지막 추종항에만 적용한다. 차량 횡가속은 스텝 시작 속도, 속도 추종은 종료 속도를 쓴다. smoothness와 shield는 원본 step의 후속 계산이다. |

검사용 GroupGuide는 차 기준 상대 s에 대응하는 Python dref를 받는 A 내부 경계다. B의
GroupPlanner와 기억은 B 소유이며 호출·초기화와 매듭 보간 API는 양측 협의 대상이다.
테스트는 원형 트랙의 고정 시각·궤적·잡음 매듭에 대해 Python 내부 함수와 비교한다.
clear/obstacle은 저장 후보를 사용하고 obstacle의 그룹 기준 d만 Python에서 공급한다.
생성기는 step을 호출하지 않는다. 항목별 오차 재현 명령은 다음과 같다.

```sh
"$build_dir/mppi_internal_tests" --gtest_filter=MPPIInternal.MaximumErrors
```

### 후속 시험 경계

- test_mppi.py의 terminal 가중치, 속도 프로파일, PP/offset 계획은 내부 단계에서 비교한다.
  PP 후보 혼합·offset 후보 삽입 및 나머지 step 기반 시험(명령, 동일 seed, 폐루프,
  shift, 실현 가능성, seam, 곡률 플래그, 장애물 fallback 활성 조건)은 전체 step에서 검증한다.
- test_side_pref.py의 순수 비용 시험은 Costs 회귀에 포함된다. 연결·TTL·히스테리시스,
  local clip 및 추종 비용 차감은 여기서 분리 검증하며 기존 7개 step 통합 시험은 후속 대상이다.
- test_exploration.py의 기본 비활성 값과 비율 검증은 생성 단계에서 검사한다. 포화된 제동
  warm start에서 fresh 후보로 회복하는 시험은 후보 구성과 step 결과가 필요하다.
- test_profiling.py의 구간별 시간 기록 및 계측 전후 명령 동일성, 실제 B 플래너를 연결한
  단일·연속 벡터, 최종 재롤아웃·명령·ROS 발행과 폐루프 시험은 후속 단계에 둔다.
