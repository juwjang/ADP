# B Phase 1 GroupPlanner 전달 및 체크포인트

## 기준
A: a6ca78df11a0ec4e0d7bb3d8e10c5210c998b7a7.
3a9ce7b 이후 인수인계 문서만 추가되었으며 API 변경 없음.
B 시작: 2b7662c7f85919629626cd0eb50bb06e9250b3d2.
GroupPlanner, 기억/잠금/전환, clip 0/1/2, clearance, scalar/batch 코사인 보간을 구현했다.
다른 B 모듈, ROS 노드, Phase 2는 제외. Python 원본과 A 소스를 보존했다.

## 환경 및 재현
WSL Ubuntu-24.04, Docker 29.1.3, misys:forza_full e59f36ceb44b.
새 adp-cpp2-dev 컨테이너만 변경했다. GCC 9.5.0, CMake 3.22.1,
Eigen 3.4.0, GTest 1.11.0, JSON 3.10.5, NumPy 1.24.4, SciPy 1.15.3.
CPU: Intel Core Ultra 7 155H.
A detached worktree: /home/user/projects/ADP/.refs/a.
컨테이너 /work는 ADP, /a는 A 참조 read-only mount.
빌드와 생성 벡터는 /tmp에만 기록한다.

WSL 저장소 루트에서 실행:
    git worktree add --detach .refs/a a6ca78df11a0ec4e0d7bb3d8e10c5210c998b7a7
    docker run -d --name adp-cpp2-dev --label adp.owner=cpp2 --mount type=bind,src="$PWD",dst=/work --mount type=bind,src="$PWD/.refs/a",dst=/a,readonly --entrypoint /bin/bash misys:forza_full -c 'sleep infinity'
    docker exec -u 0 adp-cpp2-dev bash -lc 'apt-get update -qq && apt-get install -y -qq nlohmann-json3-dev'
    docker exec adp-cpp2-dev cmake -S /work/c++2/cpp -B /tmp/adp-b-release -DADP_A_SOURCE=/a/c++1/cpp -DCMAKE_BUILD_TYPE=Release
    docker exec adp-cpp2-dev cmake --build /tmp/adp-b-release -j4
    docker exec adp-cpp2-dev ctest --test-dir /tmp/adp-b-release --output-on-failure

기존 worktree/컨테이너 생성 명령은 반복하지 않는다.
ADP_A_SOURCE로 A 경로를 지정한다. A 타깃은 add_subdirectory로 재사용한다.
BUILD_TESTING을 FORCE로 끄지 않는다.
수치 코드에는 -fno-fast-math -ffp-contract=off 적용.

## 연결
mppi_racer::b::GroupPlanner는 공용 GroupPlanner를 상속한다.
안정적인 const Track&와 b::Options를 전달한다.
TrackGeometry.data()와 Field 연결은 mppi_group_adapter에만 A 내부 헤더 의존을 한정한다.
mppi_group 핵심은 mppi_contract만 의존한다.
Options에는 MPPIParams의 half_width 및 grp_*를 명시적으로 매핑한다.
test/integration_source.py에 전체 매핑 예가 있다.

    b::GroupPlanner group(track.data(), options);
    MPPI planner(track, params, seed);
    planner.bind_group_planner(group, b::evaluate);

Track → group → MPPI 순 생성, 역순 파괴. 사용 중 참조 대상 이동/파괴 금지.
매 callback 재생성/재bind 금지. clear_memory는 B 기억만 초기화한다.
car_s는 A가 채운다. evaluator 입력은 상대 s이므로 추가 차감/modulo 금지.
scalar {}, [K,T], [1,T], zero extent 및 C-order 유지.
shape overflow, buffer 길이, knot 길이/유한성/엄격 증가를 검사한다.
H1 runtime track 갱신과 H2 public facade는 공동 합의 대상이다.
H3 A 소비 직전 buffer 검증 추가를 제안하며 B 어댑터가 전체 A 검증 공백을 해결하지는 않는다.

## 실제 검증 (2026-11-30)
- A 회귀 162개 + B 차등/연속 2개: 164/164 통과.
- 이후 추가 B.Boundaries, B.ActualStep 각각 통과. 최종 등록 총 166개.
- Python 원본: 119 passed, 1 skipped. test_node_publish.py의 rclpy import 실패로 skip.
- Python/C++ 차등: 90 인스턴스 × 35 호출 = 3150건 통과.
  clip 0/1/2, switching, clearance, switch_lock, 빈 관측, 여러 장애물,
  랩 경계, 반복 clear 포함. sides/n/계획 유무 정확 비교.
  knots/cost/dref: atol=1e-12, rtol=1e-9.
- 실제 B + A: clear/obstacle 단일 step 및 30콜백 누적 검증 통과.
  기대 그룹 응답은 비교에만 사용하며 plan/dref는 실제 B가 계산한다.
  A 시험 소스는 빌드 공간에서만 변환하고 A 원본/재생 시험은 보존.
- 별도 Debug ASan/UBSan group_boundaries 2개 통과.
  전체 A sanitizer 회귀/연속 시험은 미실행.
- 실제 B 포함 MPPI step: 30회 워밍업 후 90회.
  mean 9.4901 ms, p50 8.8416, p95 15.1287, p99/max 16.6622.
  25ms 초과 0/90. 고정 noise, samples=1024, horizon=30 조건.

## 한계와 후속 검증
- B 내부 memory snapshot 직접 비교 없이 연속 출력으로 간접 검증했다.
- exact switch-margin 및 round-half-even 전용 경계 시험은 추가 필요.
- 장애물 수별 group/scalar/batch 단독 성능 분포는 미측정.
- runtime track 교체와 A 소비부의 악성 evaluator buffer 실패 주입은 미완료.
- 운영 RNG, ROS callback 전체, Berlin 실주행은 미검증.
  이번 결과를 ROS 통합 또는 10랩 완료로 해석하지 않는다.

## 체크포인트
컨테이너 로그: /tmp/adp-config.log, adp-build.log, adp-ctest.log,
adp-python.log, adp-san-test.log, adp-performance.log.
Release: /tmp/adp-b-release. sanitizer: /tmp/adp-b-sanitize.
sanitizer 구성은 Debug 및 -fsanitize=address,undefined -fno-omit-frame-pointer 사용.
소스/재현 시험은 이 폴더에 보존. main/A 브랜치는 변경하지 않는다.

## 후속 독립 모듈
raw_confirm / merge / cond_decel / stuck_release 및 그룹 기억 직접 비교는
[PHASE1_MODULES.md](PHASE1_MODULES.md)를 참조한다.
이 문서의 이전 미완료 목록 중 그룹 기억/switch-margin/half-even 검증은
후속 시험에서 보완했다. 운영 그룹 계산은 변경하지 않았다.

## 공개 API 및 ROS 후속 구현
신규 A 68f406f 기준 어댑터 이관과 ROS 초기 통합 상태는
[PHASE1_NODE_INTEGRATION.md](PHASE1_NODE_INTEGRATION.md)를 참조한다.
전체 node 동등성/실패 인수시험 완료 전 운영 승인으로 해석하지 않는다.
