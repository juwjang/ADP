# B Phase 1 독립 모듈 후속 인수인계 — 2026-11-30

## 기준 및 구현
B 시작 96845ffc4d53c3d028d68dcf217091e49101c244.
A a6ca78df11a0ec4e0d7bb3d8e10c5210c998b7a7 유지. fetch 이후 변경 없음.
A worktree/운영 코드/공용 계약은 변경하지 않았다.

- include/raw_confirm.hpp, src/raw_confirm.cpp: RawConfig, RawCandidate,
  RawConfirmer.update/confirmed/candidates, merge_obstacles.
  후보 obs/n/last/first/done 유지. 신규 후보는 confirm_frames=1이어도 done=false.
  confirmed는 속도 0, published는 순서/속도 유지. 같은 프레임 후보 중복 연결 금지.
- include/cond_decel.hpp, src/cond_decel.cpp: cond_decel_cap.
  독립 속도 상한만 계산. MPPI 상태/결과를 수정하지 않는다.
- include/stuck_release.hpp, src/stuck_release.cpp: EscapeConfig,
  ShieldStuckRelease.consider/reset/observe/state.
  reset은 hold_start/hold_pos_s/active만 초기화한다.
  진단 reason, 수치/Boolean 필드를 별도 보관한다.
- adapter/escape_track.hpp: A TrackGeometry.project를 그대로 사용하는 projector.
  핵심 모듈은 Projector callable을 받고 A 내부 의존은 이 작은 어댑터에 격리했다.
- src/frenet.hpp: DTO 기반 modulo, s_diff, round-even 인덱싱.
  A TrackGeometry/투영/재샘플링 코드를 복제하지 않는다.
- GroupPlanner: 테스트 friend만 추가. 기존 공개 메서드/계산/메모리 동작 변경 없음.

모듈 생성자 기본값은 Python 클래스와 동일하다.
raw 클래스 min_size=.15와 node override=.08을 구분한다.
Obstacle는 항상 6필드 타입이므로 malformed shape에 해당하는 invalid_boxes는
핵심 typed API로 표현할 수 없다. 향후 ROS/동적 배열 어댑터에서 shape 검사를 해야 한다.
Track DTO는 유효한 길이/spacing/배열 크기를 가진 A 트랙이어야 한다.

## 빌드
기존 adp-cpp2-dev, /work, read-only /a와 빌드 공간을 재사용한다.
새 타깃 mppi_observations와 mppi_escape_adapter를 추가했다.
mppi_contract/core/group/group_adapter는 유지한다.
GCC 9.5, C++17 Release, -fno-fast-math -ffp-contract=off.

    docker exec adp-cpp2-dev cmake -S /work/c++2/cpp -B /tmp/adp-b-release -DADP_A_SOURCE=/a/c++1/cpp -DCMAKE_BUILD_TYPE=Release
    docker exec adp-cpp2-dev cmake --build /tmp/adp-b-release -j4
    docker exec adp-cpp2-dev ctest --test-dir /tmp/adp-b-release --output-on-failure

## 검증 체크포인트
1. Raw/merge/cond: 7200콜백 Python/C++ 차등 통과.
   후보 수, obs/n/first/last/done, confirmed, 병합 순서, cap 비교.
   confirm_frames 1/2/3, 누락, 크기/벽 경계, max_gap/TTL 주변, 랩 경계 포함.
2. Escape: 3600콜백 출력·전체 상태·reason·진단 비교 통과.
   straight test double 및 실제 A TrackGeometry 대 Python Track 포함.
   동결 boundaries.json escape_history 82콜백 실제 C++ 실행 비교 통과.
3. Group: 기존 3150콜백에 기억 snapshot 직접 비교 추가, 통과.
   switch-margin 직전/등호/직후, lock, clear, half-even 표적 41건 통과.
4. 추가 module_edges 3개: cond의 ahead/lat_window/margin/복수/랩,
   raw 신규 후보 및 통과 거리, escape config/reset 경계 통과.
   최초 십진수 경계 시험은 부동소수점 실제 값이 경계와 달라 실패했다.
   정확히 표현 가능한 입력으로 수정했으며 코드/허용오차는 변경하지 않았다.
5. 전체 Release 168/168 통과 후 동결 벡터와 그룹 표적 시험 추가.
   최종 실행 수치는 아래 최종 체크포인트 참조.
6. Python 119 passed, 1 skipped. rclpy import 실패로 test_node_publish.py skip.
   ROS node 구현/기동 결과가 아니다.
7. Debug ASan+UBSan: 7200 raw/merge/cond 및 3600 escape 차등 통과.
   이후 추가된 동결 82콜백과 module_edges는 해당 sanitizer 실행에 포함되지 않았다.

모든 부동소수점 차등은 atol=1e-12, rtol=1e-9.
Boolean, 정수, 순서, None 및 reason은 정확 비교. inf는 문자열로 부호를 보존한다.
기존 Python/벡터/기대값은 수정하지 않았다.

## 성능
Intel Core Ultra 7 155H / WSL / 동일 Release.
모듈별 100회 워밍업, 2000회 측정. 단위 us.
benchmark_modules가 0/1/3/5 장애물의 전체 p50/p95/p99/max를 출력한다.
0 장애물 escape_probe는 실제 probe가 아니라 빈 입력 조기 반환이다.
실제 ROS 40Hz 또는 전체 callback 시간 측정으로 해석하지 않는다.

module,obstacles,p50_us,p95_us,p99_us,max_us
raw_update,0,0.034,0.036,0.036,33.371
merge,0,0.035,0.036,0.037,68.377
cond,0,0.038,0.04,0.041,0.072
escape_inactive,0,0.054,0.058,0.059,2.243
escape_probe,0,0.039,0.04,0.04,0.092
raw_update,1,0.091,0.092,0.093,0.111
merge,1,0.065,0.066,0.067,0.181
cond,1,0.057,0.058,0.058,1.54
escape_inactive,1,0.04,0.041,0.041,5.21
escape_probe,1,1.19,1.4,1.48,15.353
raw_update,3,0.243,0.272,0.275,10.676
merge,3,0.111,0.113,0.128,0.192
cond,3,0.091,0.096,0.098,0.754
escape_inactive,3,0.054,0.055,0.057,0.08
escape_probe,3,1.946,2.096,2.387,59.266
raw_update,5,0.354,0.362,0.365,1.343
merge,5,0.126,0.129,0.141,0.221
cond,5,0.083,0.089,0.091,0.7
escape_inactive,5,0.041,0.043,0.043,0.061
escape_probe,5,1.39,1.657,1.737,12.008

## ROS 후속 호출 순서 (실제 node.py 대조)
raw callback마다 1회 update → confirmed → published와 merge.
제어 callback에서 동일 프레임을 반복 update하지 않는다.
Track, RawConfirmer, release 객체를 callback 사이에 유지한다.

SteeringObserver 및 필요 시 predict_state → MPPI.step →
lowpass/조향 clip → shield 또는 일반 속도 분기.
shield: shield_command → shield_stop_dist 강제 정지 판단 →
consider(forced_stop 전달), 허용 시 max(speed,creep).
일반: release.reset → speed_command → lookahead → speed_profile.
공통: cond_decel cap → visibility cap → 기존 unstick override →
start cap → release.observe(최종 실제 속도) → publish.
주의: Python unstick은 cap 뒤에서 speed를 올릴 수 있다.
이번 이식에서 이 순서를 안전 개선 명목으로 변경하지 않았다.

필요한 A 의존: TrackGeometry/project/s_diff, 투영 hint/index,
SteeringObserver, speed_profile, speed_command, predict_state, lowpass, shield_command.
projector 캡처 대상 TrackGeometry의 수명을 release 호출 전체보다 길게 유지한다.
공동 H1 track runtime 교체, H2 public facade/hint 접근,
H3 A 소비부 buffer 검증은 별도 합의 대상이다.

## 남은 검증과 범위
- raw의 원본 continuous.json 후보 snapshot 직접 대조는 아직 없음.
  별도 7200콜백의 Python 원본 실행을 기준으로 비교했다.
- 모든 escape 임계값을 nextafter 직전/등호/직후로 개별 열거하지 않았다.
  predicted_wall 감속 재시도 전용 fixture와 비유한 accel/ttc 시험 추가 필요.
- malformed 동적 배열은 typed API 밖에서 검증해야 한다.
- ROS node, 실제 주행, H1–H3 운영 통합, Phase 2는 이번 구현 범위 밖이다.
- CHECKLIST의 원래 완료 조건 중 미검증 벡터/경계가 있으므로
  기존 항목을 일괄 완료 처리하지 않는다.

## 로그 및 재개 위치
컨테이너 /tmp/adp-followup-ctest.log, adp-followup-final-ctest.log,
adp-followup-python.log, adp-followup-san.log, adp-module-performance.csv.
각 독립 시험은 CTest B.ObservationsParity, B.EscapeParity,
B.GroupExactEdges, B.ModuleEdges로 재실행 가능.

## 최종 체크포인트
전체 Release 169/169 통과 (74.29s).
이후 추가된 B.ModuleEdges 1 CTest 안의 GTest 3개 별도 통과.
최종 CTest 등록 수 170개이며 170개를 한 번의 실행으로 재수행한 것은 아니다.
