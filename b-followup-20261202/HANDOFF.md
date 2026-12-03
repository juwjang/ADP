# 공통 인수인계 1 · B 구현 및 팀 후속 작업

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

## 1. B의 역할과 완료 범위

B는 A 공개 runtime/Track/MPPI를 연결하는 GroupPlanner, 관측 확인·병합, escape 및 ROS 제어 노드를 담당한다. A의 rollout/cost/MPPI 엔진을 복제하지 않는다. Python 원본은 계산 기준이며 원 알고리즘 저자와 C++ 이식 기여를 구분한다.

| 단계 | B 구현 | 검증/인수 구분 |
|---|---|---|
| Phase 1 | 그룹 경로/측면 기억, RawConfirmer, merge_obstacles, cond_decel_cap, ShieldStuckRelease, 공개 API adapter | 독립 모듈 차등·실제 A 결선 완료. 과거 7,200 관측/3,600 escape 콜백은 과거 결과 |
| Phase 1 노드 | 지속 ControlCore, waypoint 속도 갱신, observer/delay/후처리, ROS 입력 및 /drive | 구현 완료. 실제 입력 공급자·TF 운영 인수는 별도 |
| Phase 2 | grp_merge/ramp_k/pair_w 및 Y/clip 결선 | Python 차등·OFF/ON 공동 검증 완료. A 알고리즘 변경 없음 |
| 최종 보강 | strict 비교기, odom stale, 내부 reset, 상세 로그/report/계측 | 시험 통과 범위 확보. 완전한 안전성·40Hz 인수는 미완료 |

## 2. 소스 진입점

| 소유 파일 (`c++2/`) | 함수/역할 |
|---|---|
| `cpp/src/group_planner.cpp`, `include/group_planner.hpp` | `GroupPlanner::plan`, `clear_memory`, 탐색/측면 선택·기억 |
| `cpp/adapter/group_evaluator.hpp` | `evaluate`: A 공개 GroupPlan/Field 결선 |
| `cpp/src/raw_confirm.cpp` | `RawConfirmer::update/confirmed`, `merge_obstacles` |
| `cpp/src/cond_decel.cpp` | `cond_decel_cap` |
| `cpp/src/stuck_release.cpp` | `ShieldStuckRelease::consider/reset/observe` |
| `cpp/src/control_core.cpp`, `include/control_core.hpp` | `waypoints/pose/odometry/tracked/raw/control/published/reset_explicit` |
| `ros/adp_mppi_racer/src/node.cpp` | `Racer` 생성자 subscription/timer, `received/ready/flush_timing` |
| `ros/adp_mppi_racer/test/timing_summary.py` | 기존 publisher 시작 기준 집계 |

객체 수명은 track→group→planner 선언과 역순 파괴를 따른다. 속도만 갱신할 때 객체·그룹 기억을 보존한다. raw 확인은 입력 callback에서 한 번만 갱신하고 timer에서 재확인하지 않는다.

## 3. 실제 시험 결과와 잔여 사항

| 보존 시험 | 결과 | 한계 |
|---|---|---|
| 최종 전체 Release | 191/191, A178+B13, 실패/skip 0 | 모든 입력 조합의 증명 아님 |
| 변경 범위 ASan/UBSan | 4/4 | 전체 환경 sanitizer 인수 아님 |
| 원본 Python | 120 passed | 이번 문서 작업에서 재실행하지 않음 |
| 실제 Python/C++ 후처리 | 20객체·1,520콜백 통과 | 동일 MPPIResult 주입; RNG 최적화 성능 시험 아님 |
| 추가 escape | 228콜백 통과 | 모든 실제 기하 등호면 미포함 |
| 실제 ROS | OFF216/Y214 메시지, H3 3단계 및 시험 reset 통과 | 합성·격리 domain, Berlin 아님 |
| 부하 | K1024/T30, 운영 RNG, 0/1/3/5개 | 3/5개 30.202/21.888Hz, 40Hz 미충족 |

비영 float32 observer 장기 누적, 관측 무효 계약, 모든 설정·기하 경계는 남아 있다. 기능 시험 통과를 운영 안전 승인으로 전환하지 않는다.

## 4. 팀원별 요청 및 우선순위

1. **A/B 우선 합의:** received/accepted/consumed, reset epoch/track generation, publish 정상 반환, writer 마감 계약. B가 producer를 맡고 A가 분석기와 내부 Profile을 맡는 안을 제안한다.
2. **B 후속:** 합의된 최소 계측 수정과 실패/로그 손실 시험. observer 장기 시퀀스와 잔여 escape 경계 보강.
3. **상태 추정 담당:** odom/IMU 공급자, EKF 마스크·PF motion update, 노이즈/seed/time source를 실제 graph/config로 입증.
4. **Perception 담당:** scan stamp TF authority, fallback/identity 실패 구분, 유효성 heartbeat, 0.27m extrinsic 중복 여부 증거.
5. **팀장:** 설치 스크립트·새 이미지 재현, 단일 /drive, 지도 지문/PF 초기화, 배치 미달 채점 합의. A 차체 형상 의견은 별도 검토하며 B가 half_width 등을 변경하지 않는다.

Berlin은 위 안전성·GT-free·계측/평가 계약과 팀 승인 뒤 진행한다. A의 488점 기하 검증은 폐루프 결과가 아니다. 요청5/실제4 사례(seed2026 lap2/4,2030 lap1,2031 lap6/9)는 삭제하거나 4개 군으로 재분류하지 않는다.

## 5. 전달과 재현

소스 clone만으로 컨테이너의 대용량 trace/CSV, race_stack/f110_msgs overlay까지 확보되지는 않는다. 설치 문서의 외부 의존성과 성능 문서의 원시 자료 경로·해시를 함께 전달한다. 컨테이너 삭제 전에 원시 증거를 별도 보관해야 한다.

이번 회차는 git fetch로 A 문서 기준을 확인했고 A 브랜치를 병합하지 않았다. 기존 문서를 보존하며 잘못 표현된 입력 소비 의미만 문서에서 정정한다.

[기존 최종 인수 증거](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/FINAL_NODE_ACCEPTANCE.md) · [시험 요약·원시 자료 SHA-256](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/test/acceptance_results.json) · [실제 138개 파라미터](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/test/acceptance_parameters.json)


## 2026-12-03 2차 추가 검증 업데이트

기존 본문의 결과는 당시 기록이다. 최신 범위는 [추가 안전성 검증](SAFETY_FOLLOWUP_VALIDATION.md)과 [seed 2029 분석](SEED2029_STOP_ANALYSIS.md)을 따른다. double/wire 각각 4,800콜백 장기 주입 차등과 관찰된 기하142기록을 추가했고, 비유한 tracked/raw 및 escape 설정 결함을 수정했다. 크기 계산의 할당 전 검사를 보강했다. 최종 시험 결과/지문은 [결과 JSON](followup_results.json)에 별도 보존한다.

seed 2029 대상 실행 원본이 없어 인과 분석/replay는 차단이다. 실제 엔진 장기 폐루프 float32 영향, 모든 기하·설정 조합, 외부 validity/TF/reset 및 A/B 계측 합의는 잔여다. Berlin 주행은 실행하지 않았으며 운영 승인 보류를 유지한다.
