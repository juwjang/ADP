# 공통 인수인계 2 · 안전성 시험과 운영 인수 잔여

2026-12-02 · 담당 B 주성호 · 팀 공유용. 운영 승인 문서가 아니다.

## 기준 커밋과 읽는 순서

| 구분 | 전체 SHA |
|---|---|
| B 증거/작업 시작 HEAD | `b662e6aa7ca569311388c9d61fcc57b6f575638a` |
| 검증된 B 구현 | `d7b6b392089c35095112b4904de2e6ab89ebc00f` |
| 고정 수치 A | `80ad37c9aa0b9e618c76e59eeefcb6db3750082c` |
| A 신규 문서·분석기 | `2f56002ca53ffd423a754b405f1e8f0d9cef8fc3` |

이번 변경은 문서와 보존 CSV 재분석뿐이다. 운영 코드·수치 엔진·파라미터는 변경하지 않았다.
새 회귀/부하/주행을 실행한 것으로 과거 시험을 재표기하지 않는다.
새 문서 사이 링크는 `주성호` 브랜치, 기존 소스·증거 링크는 위 전체 SHA로 고정했다.
문서 전달 커밋은 GitHub 파일 History 및 전달 메시지에서 확인한다.

[공통 인계](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/HANDOFF.md) · [안전성](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/SAFETY_ACCEPTANCE.md) · [성능](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/PERFORMANCE_REPORT.md) · [A/B 계측](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/TIMING_INTEGRATION.md) · [설치](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/BUILD_DEPENDENCIES.md)

## 1. 완료된 기능 시험

### 비교기 강화

`strict_trace.py`는 두 값이 모두 유한할 때만 `abs(actual-reference) <= 1e-12 + 1e-9*abs(reference)`를 적용한다. ±inf는 부호까지 같아야 하고 현재 joint 필드는 NaN을 거부한다. 이산값·Boolean·방향은 정확 비교한다. shape/size/offset/프레임 수와 파일 범위를 검증하며 OFF는 비트 및 payload SHA-256 모두 비교한다. 32개 비유한 조합·허용오차 경계·손상 metadata 음성 대조와 보존 trace 12쌍 통과다.

### 실제 Python 노드 연속 차등

`node_parity.py`가 원본 `python_reference/mppi_racer/node.py`의 MPPIRacer와 실제 callback을 실행한다. Python 수식을 다시 작성하지 않고 sys.settrace로 원본 지역변수를 읽는다. C++ ControlCore에 같은 MPPIResult를 주입한다.

20개 인스턴스 1,520콜백에서 waypoint 중복 끝점/속도 갱신, raw/tracked·generation·병합, jitter/shift, observer·delay, LPF/clip, shield/forced_stop/escape, lookahead/profile 0/1/2, cond/visibility 랩 경계, unstick/start cap 및 최종 float32 wire 명령을 비교했다. LPF/base_speed/cond/visibility/unstick/start_cap 중간값을 포함한다. 지속 shield 시 실제 escape 활성화도 단언했다.

**남은 차이:** 시험 observer feedback은 Python double 기준을 맞춘다. 운영 C++는 실제 발행 float32 값을 다시 반영하므로 비영 조향 장기 궤적의 동등성이 완전히 입증된 것은 아니다. 허용오차를 넓혀 해결한 것으로 보고하지 않는다.

### H3 및 실제 ROS 정지

ControlCore 기존 15조합에 같은 rank의 잘못된 extent를 추가해 18조합을 확인했다. 별도 `mppi_racer_fault_test`는 실제 A evaluator의 PP scalar/후보 [K,T]/최종 [1,T] 경계에 malformed 결과를 주입한다. 실제 subscriber에서 0 조향·0 속도 및 후속 41개 정지 메시지, 추가 evaluator 호출 없음과 observer target 0을 확인했다. 정상 +inf TTC는 오류가 아니다.

생산 노드에는 시험 주입 매크로가 없다. 최초 입력 미준비는 발행하지 않고 pose/odom stale은 0/0을 발행한다. stale은 fault latch와 달라 fresh 입력이 오면 회복한다. H3 fault는 creep/unstick으로 해제되지 않는다. 최초 입력 누락·비유한 상태 및 잘못된 waypoint 관련 코어 시험과 실제 ROS OFF/Y smoke는 기존 증거에 있다. 모든 센서 실패 조합의 실제 ROS 시험 완료를 주장하지 않는다.

## 2. 명시적 reset 계약과 결과

`ControlCore::reset_explicit(now)`는 내부 API다. 운영 ROS reset 서비스와 자동 재출발은 활성화하지 않았다.

| 상태/조건 | 현재 동작 |
|---|---|
| fault 없음 / geometry fault | reset 거부; 형상 변경 원인을 기존 트랙으로 해제하지 않음 |
| pose/odom/tracked/마지막 0속도 발행 | finite, 미래 아님, state_timeout 이내 필요 |
| 차량 속도 | finite, 절댓값 ≤0.1; 마지막 발행 speed는 정확히 0 |
| raw 활성 | validity/freshness 계약 미확정으로 reset 거부 |
| track·waypoint·최신 pose/odom/tracked | 유효 상태를 새 코어에 전달 |
| planner/warm start/prev_u/RNG | 공개 make_planner/bind로 새 생성; 설정 seed부터 재시작 |
| A/B 측면·그룹 기억 | 새 planner/group으로 초기화 |
| shift/이전 제어/observer/stuck release | 초기화, 0 명령 관측 |
| generation | 이전 값+1 |
| 실패 | 임시 코어 생성/검증 후 noexcept 교체; 실패 전 기존 latch 유지 |

20콜백으로 실제 warm history를 만든 뒤 fault→reset하고 새 동일 seed 코어의 다음 5콜백 명령·그룹 기억과 정확 일치했다. factory 실패의 원자성도 시험했다. 시험 ROS reset callback은 0/0을 유지하고 다음 callback부터 정상 명령을 허용했다. 운영 서비스 이름·권한·관측 재수신 조건은 공동 합의 대상이다.

## 3. Escape 및 설정 경계

기존 3,600콜백/동결82/21 threshold 시퀀스를 유지하고 추가228콜백을 실행했다. stationary_s_max/ahead_min/corridor_min/wall_min/pred_gap_min/speed/speed_min/predict_s의 nextafter 구성 주변과 NaN/±inf accel/TTC, 진입·해제 상태를 비교했다. nextafter 설정만으로 모든 실제 기하값이 정확히 등호면에 도달했다고 주장하지 않는다.

control_rate, dt, samples/horizon, speed_step 범위, 가속/제동 gain, 핵심 finite/range 및 visibility 길이 검사가 있다. speed_step 0/음수는 원 Python/A 인덱싱 계약대로 허용한다. 모든 극단 크기·squeeze/escape 설정 조합을 열거하지 않았다. 생성 후 파라미터는 ROS guard가 거부하므로 cached horizon/dt와 실행 설정 불일치를 막는다. 재구성은 검증한 시작 설정으로 재시작한다.

## 4. 관측 무효와 Berlin 차단 조건

ObstacleArray의 실제 필드는 header와 obstacles다. 빈 정상 관측과 TF 실패로 생긴 빈/identity 관측을 표시하는 validity 비트가 없다. raw/tracked 중단을 pose/odom stale과 동일한 정책으로 처리하는 계약도 미확정이다. B는 수신 시각을 기록하지만 이를 유효 관측 증명으로 쓰지 않는다.

- 상태 추정: odom_GT→EKF/PF 및 Gym IMU 의존 제거의 실제 증거 필요.
- Perception: 추정 pose 기반 TF, scan stamp 일치, 최신 TF fallback/identity 실패 정책 필요.
- B: float32 장기 영향, 기하 임계면, raw-enabled reset 계약 및 잔여 설정 경계 필요.
- 평가: 지도 지문, 초기 pose/PF 수렴, 단일 /drive, GT 채점 경로 격리 및 배치 미달 처리 합의 필요.
- 성능: 현 환경 3/5 장애물에서 40Hz/25ms 미충족. 안전성 승인과 별개로 해결/수용 기준 필요.

**최종 인수 보류, Berlin 0회.** 이 문서는 기능 시험 증거이며 실차/운영 안전 인증이 아니다.

## 5. 재현 진입점

기존 빌드와 overlay를 갖춘 컨테이너에서 다음을 실행할 수 있다. 이번 문서 작업에서는 재실행하지 않았다.

```bash
ctest --test-dir /tmp/adp-phase2-release -R '^B[.](StrictComparator|NodeParity|ControlCore|EscapeAdditionalEdges)$' --output-on-failure
# 별도 시험 바이너리와 격리 ROS domain을 사용하는 빌드/시험 스크립트
bash /work/c++2/cpp/test/build_acceptance_ros.sh
```

전체 빌드 조건·외부 A worktree는 설치 문서를 따른다. H3/reset 시험을 운영 domain에서 실행하지 않는다.

[기존 최종 인수 증거](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/FINAL_NODE_ACCEPTANCE.md) · [시험 요약·원시 자료 SHA-256](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/test/acceptance_results.json) · [실제 138개 파라미터](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/test/acceptance_parameters.json)


## 2026-12-03 2차 추가 검증 업데이트

기존 본문의 결과는 당시 기록이다. 최신 범위는 [추가 안전성 검증](SAFETY_FOLLOWUP_VALIDATION.md)과 [seed 2029 분석](SEED2029_STOP_ANALYSIS.md)을 따른다. double/wire 각각 4,800콜백 장기 주입 차등과 관찰된 기하142기록을 추가했고, 비유한 tracked/raw 및 escape 설정 결함을 수정했다. 크기 계산의 할당 전 검사를 보강했다. 최종 시험 결과/지문은 [결과 JSON](followup_results.json)에 별도 보존한다.

seed 2029 대상 실행 원본이 없어 인과 분석/replay는 차단이다. 실제 엔진 장기 폐루프 float32 영향, 모든 기하·설정 조합, 외부 validity/TF/reset 및 A/B 계측 합의는 잔여다. Berlin 주행은 실행하지 않았으며 운영 승인 보류를 유지한다.
