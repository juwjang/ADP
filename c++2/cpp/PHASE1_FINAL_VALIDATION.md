# Phase 1 잔여 검증 체크포인트

2026-12-01. **부분 완료: 최종 노드 완성/운영 승인 문서가 아니다.**

기준 B: 5184c93520ac78f27f7aee4f1a200fde2dc993d6.
결선 A: 80ad37c9aa0b9e618c76e59eeefcb6db3750082c.
Phase 1 A/B 기준 f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029 /
1648c8bef7032cfe56c3152f4c86f2842333637b 유지.

## 이번에 실행한 변경과 결과

운영 소스 변경 없음. test/control_core_test.cpp에
Control.H3MalformedResponseMatrixKeepsStopLatched 추가.
실제 A 엔진과 B ControlCore를 사용하며 A validation을 복제하지 않는다.

PP scalar / 후보 [K,T] / 최종 [1,T] 각각 다음 5종, 총 15조합을 실행:
잘못된 rank/shape, 짧은 buffer, 긴 buffer, 빈 buffer, evaluator 예외.
scalar 짧은/빈 값은 0개, 긴 값은 2개다.
K=8/T=5/grp_plan=1/pp_fraction=.25/shield_speed=1.5.
NodeConfig shield_stuck_escape=true, unstick_s=.001, unstick_speed=2.0.

모든 조합에서 최초 실패 1회, 0/0 정지 명령, fault latch,
후속 .05/1/3초 callback의 evaluator 재호출 없음과 계속 정지,
발행값을 published()에 전달한 뒤 observer target=0을 검사했다.
정지 이전 observer target=.2를 설정했다. 실제 ROS 발행 시험은 아니다.
기존 비유한 steer/accel/speed 및 정상 +inf TTC 시험도 함께 통과했다.

Release B.ControlCore 1/1 CTest, 내부 7/7 GTest 통과.
Debug ASan+UBSan B.ControlCore 1/1 CTest, 내부 7/7 GTest 통과.
CTest 등록 단위는 기존 타깃 내부 추가이므로 전체 등록 수를 189로 올리지 않는다.
최초 실행에서는 기본 shield_speed=0이 escape 생성자 계약을 위반해 실패했다.
시험 설정만 유효값 1.5로 수정했다. 기대값/허용오차/운영 validation 변경 없음.

```bash
# 기존 컨테이너 내부
cmake --build /tmp/adp-phase2-release --target control_core_tests -j4
ctest --test-dir /tmp/adp-phase2-release -R B.ControlCore -V
cmake --build /tmp/adp-phase2-sanitize --target control_core_tests -j4
ASAN_OPTIONS=detect_leaks=1 UBSAN_OPTIONS=halt_on_error=1 ctest --test-dir /tmp/adp-phase2-sanitize -R B.ControlCore -V
```

로그: 컨테이너 /tmp/adp-final-h3.log, /tmp/adp-final-h3-san.log.
기존 빌드의 고정 A 경로 및 sanitizer 설정은 PHASE2_GROUP_HANDOFF.md 참조.

## 미완료 및 다음 작업

이번 체크포인트는 요청 전체를 완료하지 않았다. 사용량 범위에서 검증된 H3 시험만 보존했다.
- 우선순위 1: 실제 Python node runner와 동일 MPPIResult/시각 주입의 전체 연속 차등 미구현.
- H3: 같은 rank 내 잘못된 extent의 별도 열거 및 실제 ROS stop 발행 검증 추가 필요.
- escape 미검증 임계값과 설정 유효성 확대 미완료.
- 명시적 리셋 미구현. 자동 재출발 및 ROS reset service 추가 없음.
- 상세 log/profile/report 미구현. 기존 형식 유지.
- 이번 변경 이후 전체 Release 188개, Python 전체, ROS colcon/OFF/Y smoke,
  Phase 2 OFF/Y 재실행 없음. 이전 통과 결과를 신규 실행으로 계산하지 않는다.
- Berlin 자료/실행 절차 추가 조사 미완료. 노드 안전성 인수, 공동 reset/관측 정책,
  장시간 센서 부하 검증 및 A 공식 OFF/Y 공동 검증 전 주행 승인 불가.

다음 작업은 원래 요청의 우선순위 1부터 이어간다. 현재 시험을 전체 노드 동등성,
리셋 안전성 또는 creep 활성 상태의 모든 내부 상태 조합 검증으로 확대 해석하지 않는다.


## 후속 인수 작업

최신 구현·실행 증거 및 실제 남은 조건은 [FINAL_NODE_ACCEPTANCE.md](FINAL_NODE_ACCEPTANCE.md)를 참조한다.
위 H3-only 기록은 이전 커밋의 체크포인트이며 최신 작업 전체 범위를 뜻하지 않는다.
