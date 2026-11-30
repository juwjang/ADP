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
