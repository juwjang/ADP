# B — 추가 안전성 검증 결과

2026-12-03 · 2차 추가 작업 · Berlin 운영 승인 아님

## 기준 및 결과 범위

안전성 수정 commit `06166e5`, 시험 포함 검증 commit `386725f8cd6c31a5f89c007ce990be18aae30cca`.

시작 B `0e3892a10a270a4c28bdba6fc991c839ef6e300b`, 고정 A `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`. 기존 WSL과 `adp-cpp2-dev`를 재사용했다. A 수치 소스·원본 Python·운영 ROS node.cpp·공통 계측 파일은 변경하지 않았다. 새 원격 noise-test-1203은 별도 소스/하니스 묶음으로 읽기 전용 조사했고 병합하지 않았다.

## B-02: 장기 observer — 지정 시퀀스 완료, 전체 폐루프 동등성은 미검증

기존 node_parity runner를 확장했다. `--long`은 4개 지속 인스턴스 각각 1,200콜백, 총 4,800콜백이다. 원래 double 정책과 `--wire` float32 정책을 별도로 실행한다. 합계 9,600콜백의 Python/C++ 차등 비교이며, 추가로 각 시퀀스의 반대 정책 C++ 재생을 수행해 정책 차이를 집계한다.

Python 어댑터는 원본 publish를 실행한 뒤 실제 float32 steering/speed를 observer와 release에 재반영한다. 원본 파일을 수정하지 않는다. C++은 운영과 같이 control 결과를 float32로 변환한 뒤 published에 전달한다. 비영 좌우 steering·한계 clipping·LPF .4·delay 0/.03·jitter(.025/.018/.04/.027)·속도 0/.08/1.2/6·shield 진입/해제·실제 escape 활성·waypoint 속도 갱신·stale 및 fresh 복구를 포함한다.

| 비교 | 최대 절대오차 / 결과 |
|---|---|
| 동일 wire 정책 observer / target / 최종 double 명령 / steer_now | 모두 0 |
| 동일 wire 정책 다음 예측 state | 4.440892098500626e-16 |
| 실제 float32 wire 명령 | 정확 일치 |
| double ↔ float32 observer | 1.4837834960701457e-8 |
| double ↔ float32 target | 1.4872682474464938e-8 |
| double ↔ float32 예측 state | 8.646939386736108e-9 |
| double ↔ float32 planner steer_now | 1.4837834960701457e-8 |
| double ↔ float32 최종 명령 / 상태 분기 변경 | 오차 0 / 변경 0 |
| 실제 escape 활성 | case18/19 각각 144콜백, stale 각24콜백 |

허용오차는 기존 `atol=1e-12, rtol=1e-9` 그대로다. 이산 escape 활성과 wire 명령은 정확 비교한다. 시나리오별 최대·절대오차 합은 `observer_wire.json`, `observer_double.json`에 보존한다. 절대오차 합은 오차 표본의 합이며 동역학 상태의 누적 드리프트를 의미하지 않는다.

**동일 MPPIResult 주입 시험**이다. 예측 state/steer_now 차이가 실제 최적화와 폐루프에 피드백되는 장기 Python/C++ 실엔진 replay를 새로 수행한 것은 아니다. 전체 회귀에 포함된 기존 실제 엔진 결정적 시험과 구분한다. 따라서 모든 노면·폐루프 안전 분기 불변을 주장하지 않는다.

## B-03: 실제 기하 임계면 — 확장 표본 완료, 전 기하 조합은 부분 완료

`escape_geometry.py`는 원본 Python `_safe`의 실제 locals를 sys.settrace로 관찰하며 C++의 동일 private safe를 시험 friend로 호출한다. 알고리즘은 변경하지 않았다. 단순 설정값 주변이 아니라 관찰된 값을 threshold로 사용한다.

- 앞 간격, 통로 폭, 정적 벽, 예측 장애물 간격, 예측 벽의 직전/등호/직후 15건. 앞/벽/예측 간격은 **C++ details와 threshold의 정확한 등호**도 단언한다. 통로 내부 수치는 Python locals로 관찰하고 C++은 인접 threshold에서 좌우 판정/사유/출력으로 대조한다.
- stationary_s_max는 실제 wrap 차이 `s_diff(.05,0)`를 사용한다. decimal .05와 동일하다고 가정하지 않는다.
- 상대 s=0/99.9, vs/vd=(0,0),(-.4,.2),(.4,-.2), predict_s=.1의 인접값 및 .3, 후보 speed=.3/.25/.2/.15/.1 조합 120건. 실제 예측 종료 t도 기록한다.
- 활성 상태 speed=.3 직전/등호/직후, forced_stop와 hold 후 복귀, predicted_wall로 full-speed가 거부되고 낮은 후보가 허용되는 재시도.
- 142개 요약 기록: 직접 probe 비교 141회(기준 관찰 포함), 상태 시퀀스 29콜백. `escape_geometry.json`에 실제 값·사유 보존.

초기 fixture 실패도 보존했다: 정적 벽 시험이 예측 벽에 먼저 걸려 yaw/steer=0의 독립 fixture로 수정했다. `.125-.1`이 .025보다 작은 부동소수점 hold 상태는 알고리즘을 완화하지 않고 다음 callback(.15)의 정상 복귀로 검증했다.

predict_s/speed_min은 기하 안전거리처럼 독립적인 비교면이 아니다. 유효 최소 속도 포함 후보와 실제 예측 t를 확인했으나, 모든 곡선 지도·장애물 배치의 등호면이나 predicted_gap의 모든 저속 재시도 조합을 완전 열거하지 않았다. 기존 228콜백 및 전체 escape 회귀도 별도로 유지한다.

## B-04: 입력·파라미터와 실제 수정

| 항목 | 결과 및 수정 |
|---|---|
| NaN/±inf tracked 6필드 | 기존 구현이 정지하지 않는 실패를 재현. planner/merge 전 fault latch, 거부된 heartbeat는 reset freshness로 인정하지 않음. 빈 정상 메시지는 그대로 허용 |
| NaN/±inf raw 4필드 | 원본에서 frenet.hpp 정수 변환 sanitizer 오류 재현. RawConfirmer valid에서 finite 검사로 인덱싱 전 거부. raw 필터의 거부이며 전체 관측 validity 선언은 아님 |
| 비유한 escape 설정 | 원본 생성자가 predict_s=inf 등을 허용함을 루프 실행 없이 재현. 12개 설정과 차체/물리 인자의 finite 검사 추가. inf 예측 루프를 실제로 돌리지 않음 |
| samples×horizon | 공유 DenseArray overflow 및 0축 shape 시험. B 생성자에서 [K,T,2], [K,T+1,4]의 vector 최대 원소 수 초과를 나눗셈으로 선검사. INT_MAX 조합도 할당 없이 거부 |
| 빈 Track DTO·틀린 배열 | GroupPlanner 빈/불일치 DTO 거부, waypoint 5배열 길이와 NaN/inf, 빈 입력 거부 |
| 상태 NaN/inf | x/y/yaw/v 전체 정지·래치 단언 |
| speed_step 계약 | horizon5에서 0,-1,-6,5 허용, -7,6 거부. 유효 음수 인덱스를 제한하지 않음 |
| margin_squeeze·group | 무효 floor 0/음수/NaN/inf 거부, .05/.25 허용. merge/ramp/pair 유효 결선 유지 |
| escape 모순 | shield_fix 충돌, speed_min=0 또는 speed 초과, shield_speed 초과, ttc_floor 등호, predict_s=0 거부 |
| 실행 후 dt/horizon | 실제 ROS parameter service에서 변경 거부 확인 |
| geometry fault/reset | 기존 관련 코어 회귀 유지. 잘못된 tracked heartbeat로 reset 불가 추가 |

raw 비유한 필터, tracked latch, escape finite 검사가 재현 결함 수정이다. 크기 선검사는 안전한 할당 전 방어 보강이며 거대한 메모리를 할당하여 OOM을 재현하지 않았다. finite지만 메모리가 부족한 모든 크기 조합을 제한하는 정책은 아니다.

임의 finite 음수 거리/경계의 의미, 모든 상호 모순 설정, malformed raw DTO 직접 호출 전체를 새 계약으로 규정하지 않았다. 정상 빈 관측과 외부 Perception 실패는 현재 메시지만으로 구분 불가다. 새 validity 인터페이스·raw 활성 reset·운영 reset 서비스·자동 재출발은 미구현/합의 대기다.

## 실행 명령과 최종 증거

컨테이너 안에서 실행한다. 상세 최종 수·지문은 `followup_results.json`을 기준으로 한다.

```bash
cmake --build /tmp/adp-phase2-release -j2
ctest --test-dir /tmp/adp-phase2-release --output-on-failure
cmake --build /tmp/adp-phase2-sanitize --target control_core_tests module_edges escape_parity node_parity -j2
ctest --test-dir /tmp/adp-phase2-sanitize -R 'B.(ControlCore|ModuleEdges|EscapeObservedGeometry|EscapeAdditionalEdges|NodeParity)' --output-on-failure
bash /work/c++2/cpp/test/run_followup_ros.sh
# 개별 장기 및 기하 시험
bash /work/c++2/cpp/test/run_node_parity.sh /tmp/adp-phase2-release/node_parity --long --wire
bash /work/c++2/cpp/test/run_node_parity.sh /tmp/adp-phase2-release/node_parity --long
python3 -B /work/c++2/cpp/test/escape_geometry.py /tmp/adp-phase2-release/escape_parity
```

최종 회귀 **PASS**: Release 194/194(기존191+신규3), 126.24초; 변경 범위 ASan/UBSan 5/5, 12.86초; 실제 ROS OFF/Y 298/288 메시지, 비유한 tracked 뒤 정지41/40개, H3 3단계 각40개 정지 및 시험 reset 통과. ROS는 격리 domain71, 합성 원형 waypoint이며 Berlin이 아니다. 현재 원본 Python 전체120개는 재실행하지 않았고 과거 결과다. 신규 노드 차등은 원본 Python callback을 실제로 실행했다.

raw 수정 전 오류는 별도 임시 빌드의 `-fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all`로 재현했다. 원본은 git HEAD에서 추출한 `/tmp/adp-prefx-raw.cpp`; `/tmp/adp-followup2-prefx-raw.log`에 오류가 있다. tracked/escape 설정의 수정 전 실패 로그도 보존했다. 실패 시험 삭제·허용오차 확대는 없다.

운영 소스 변경은 control_core.cpp/raw_confirm.cpp/stuck_release.cpp다. stuck_release.hpp friend는 시험 접근용이며 명령 계산을 바꾸지 않는다. ROS 변경은 시험 파일뿐이다. A-05 관련 control_core.cpp 접점은 크기 선검사와 tracked finite/freshness 검사만이며 timing/received/consumed 계약은 재설계하지 않았다.

## 전달 메시지와 후속 작업

**A 담당자:** 고정 A 엔진을 유지한 B의 비유한 관측·escape 설정·크기 검사 보강입니다. control_core.cpp의 tracked 거부 시 fault latch 및 reset freshness 무효화가 추가됐으므로 A-05 결선에서 이 접점만 확인 부탁드립니다. 공통 계측 producer/분석기/파일 계약은 변경하지 않았습니다. float32 장기 주입 차등은 통과했으나 실제 엔진의 장기 폐루프 영향은 별도 인수입니다.

**팀장:** seed 2029 원인은 원본 run 입력 부족으로 확정하지 않았습니다. 요청 자료는 SEED2029_STOP_ANALYSIS.md에 정리했습니다. 새 노이즈 시험 키트는 별도 사본으로 유지했으며 이번 B 검증을 그 사본이나 Berlin 승인으로 확대하지 않습니다.

다음은 대상 정지 로그 수령·offline replay, 실제 엔진 장기 float32 replay, 잔여 기하/입력 계약 합의, A/B 계측 역할 합의다. 기존 GT-free/TF·40Hz 성능 인수 차단도 해소되지 않았다. 메시지는 초안으로만 제공하며 외부 발송하지 않았다.
