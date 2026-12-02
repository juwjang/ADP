# A 담당자 인수인계 · 계측 v1 대조와 공동 계약안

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

## 1. 감사 결론

B는 이미 timer/입력 callback, step, publish 시작/반환과 상세 로그를 생산한다. A-05 producer를 별도로 중복 구현하기보다 현재 B를 최소 확장하고 A 분석기/무결성 계약과 결선하는 안을 제안한다. **확정된 팀 계약이나 v1 호환 완료가 아니다.** A 문서는 구 B3325577 기준 설명을 포함하므로 최신 B d7b6b39 코드와 직접 대조했다.

## 2. A v1 ↔ B 실제 대응표

| A v1 파일·필드 | B 파일·필드/지점 | 대응 판정 및 필요한 변경 | 담당 제안 / 합의 |
|---|---|---|---|
| run_metadata.json schema_version/run_id/config_id/clock_domain | 전용 파일 없음; acceptance JSON은 사후 증거 묶음 | run별 ID·실제 시계 식별자·설정 해시 추가 | B 생산/A 검사, 필요 |
| writer_status/termination/callback_count/input_counts/log_dropped_count | 독립 마감 카운터 없음 | drain/flush 후 최종 metadata, 오류·overflow 누적 필요 | B/팀, 필요 |
| callback_timing.csv callback_id/cb_start_ns | timing_path 동일 이름 | timing ON에서 모든 timer 진입 증가; OFF는 안 셈 | B, 조건 명시 |
| cb_end_ns | pending_end_ | 문자열 row 구성 직후 마지막 계측점; C++ 함수 완전 반환 시각 아님 | B/A, 논리 종료 정의 합의 |
| publish_begin_ns/end_ns | drive_publish_ns/publish_return_ns | 정상 기록 행은 각각 직접 대응; 예외 경로 미보장 | B, 예외 마감 추가 |
| published/outcome/reason | bool(cmd)/status | 성공 행에서는 대응; optional 명령 존재를 성공 반환과 일반화 금지 | B core/ROS, 필요 |
| core_start_ns/core_end_ns | 없음 | control 호출 전체 경계 추가; post_end를 core_end로 대체 금지 | B, 필요 |
| step_start_ns/step_end_ns | step_begin_ns/step_end_ns | 정상 반환 step 경계 대응; 예외 때 end=0, A 공란 계약과 다름 | B/A, 필요 |
| bookkeeping_end_ns | pre_timing_write_ns | observer·기존 CSV/report 갱신 뒤 시각; 정확히 같은 책임 구간 아님 | B, 명칭/경계 합의 |
| ready_ns/timer_expected_ns | 없음 | 실제 executor-ready/예정 시각 미측정 | B, 선택 공란 |
| stop/shield/escape_active/publish_error | status, detail shield, Drive.stop | 독립 플래그와 실패 단계 필요; speed=0으로 추론 금지 | B, 필요 |
| geometry_generation/reset epoch/n_obs | core generation, detail n_obs; timing 행 없음 | 입력 snapshot과 같은 행에 연결, reset epoch 신규 제안 | B/A, 필요 |
| input_events.csv received_seq/ingress_ns | inputs_[kind].seq/received, callback 행에 마지막 값만 | 수신 이벤트 전량 파일 없음; timer 사이 덮어쓴 수신 복원 불가 | B, 추가 |
| accepted/reason | waypoint bool 외 명시적 결과 없음 | 실제 코어 수용 결과 DTO/진단 필요 | B/A, 핵심 합의 |
| callback <kind>_seq = consumed | 현재 마지막 received seq | 의미 다름. 이름만 바꿔 v1로 변환 금지 | B/A, 핵심 합의 |
| header_stamp_ns/header_clock_domain | 미기록 | 실제 ROS clock와 별도; 변환 검증 없으면 차감 금지 | B/공급자, 필요 |
| A 내부 Profile | timing prepare/sample/rollout/cost/update/final/total_ms | A 공개 Profile 재사용 중, total은 외부 step과 다름 | A 유지/B 저장 |
| trace와 timing 결합 키 | detail t만, timing callback_id 별도 | 공통 (run_id,callback_id) 부여 필요 | B/A, 필요 |

B 입력 ready는 subscription callback 처리 완료이며 executor-ready가 아니다. pending row는 다음 callback 시작에서 기록되고 마지막은 destructor에서 기록한다. 강제 종료·쓰기 실패·꼬리 손실을 독립 검증하는 metadata가 없다. 현재 CSV의 연속 ID만으로 완전한 로그라고 판정할 수 없다.

## 3. received/accepted/consumed 실제 동작 감사

아래는 현재 코드의 분기 감사다. 신규 ROS 실패 주입 실행 결과가 아니다.

| 상황 | 현재 코어 동작 | 현재 inputs_ 기록의 한계 |
|---|---|---|
| 동일 waypoint 재수신 | finite/shape 확인 후 속도 close이면 true, 객체/generation 그대로 | received는 증가하나 실제 활성 track을 만든 버전은 종전일 수 있음 |
| 잘못된 waypoint | 길이/finite 오류는 false, 기존 상태 유지. 형상 변경은 fault+geometry_fault | 거부에도 received/ready 최신값으로 덮임; 소비로 오인 가능 |
| 속도만 갱신 | prepare/apply 성공 후 generation 증가, 객체와 기억 유지 | track generation은 순수 geometry 세대가 아님 |
| 비유한 pose/odom | setter는 저장; control에서 finite 검사 후 fault 가능 | accepted=유효 입력이라는 정의와 불일치. 저장/사용/거부 단계 계약 필요 |
| raw 비활성 | ROS 구독 자체 없음 | raw seq0은 비활성/미수신 구분 metadata 필요 |
| raw 활성·track 미준비 | callback 수신 후 core raw는 return | seq 증가/ready 기록되지만 confirmer 상태는 갱신 안 됨 |
| RawConfirmer generation 변경 | 속도 갱신 직후 즉시 초기화 아님; 다음 raw callback에서 새 confirmer로 한 번 갱신 | 수신 seq만으로 상태 세대·이전 기여 추적 불가 |
| tracked/raw 병합 | tracked가 published_ 덮어쓰고 refresh; raw update도 refresh | 누적 raw 후보·confirmed에 여러 이벤트 기여; 마지막 raw seq 하나가 전체 계보 아님 |
| 입력 여러 callback 재사용 | 입력 callback 없으면 core 상태 유지 | 동일 received seq 재사용은 관측 가능하나 accepted/consumed 증명 아님 |
| reset | 새 core에 유효 track/pose/odom/tracked 전달, generation+1; 노드 inputs_는 유지 | sequence는 실제로 초기화되지 않지만 epoch/생성 상태 키 없음 |

따라서 기존 acceptance 문서의 “실제 소비한 최신 callback 표본” 표현을 **마지막 수신 callback 표본**으로 정정한다. 기존 input age와 ingress→publish는 수신 기준 진단이며 실제 사용한 관측의 age라고 보증하지 않는다.

## 4. 제안 계약 — A/B 승인 대기

1. B가 ROS timer/입력 callback과 세 파일 생산을 소유하고 A는 분석기·내부 MPPI Profile을 소유한다.
2. 프로세스마다 고유 run_id. callback_id는 모든 timer 진입 증가. input sequence는 종류별 수신 순서이며 reset 중에도 run 내 연속 유지.
3. received는 수신, accepted는 실제 수용 결과, consumed는 실제 제어에 사용한 accepted 이벤트 키. 동일 입력 재사용은 동일 키를 유지한다. nonfinite 저장과 검증 시점은 별도 reason으로 분리할지 합의한다.
4. pose/odom 최신값 덮어쓰기 정책에서는 소비 역행을 허용하지 않는 안을 제안한다. A 현재 분석기는 2→1을 통과시키므로 생산자 증거와 분석기 검사를 함께 결정한다.
5. tracked/raw는 병합 상태의 갱신 버전과 기여 입력 키를 구분한다. raw_seq는 confirmer 마지막 갱신 키, 전체 후보 계보는 선택 상세 모드로 제안한다.
6. reset_epoch와 track generation을 분리한다. generation은 현재 속도 프로파일 갱신도 포함하므로 geometry_generation 명칭을 문서로 정의한다.
7. SingleThreadedExecutor의 callback 진입 기준으로 snapshot 확정. fault/stale/미준비 분기에서 실제 참조한 입력만 consumed로 표시하는 기준을 정한다.
8. publish 시작과 정상 반환을 분리한다. 반환 뒤 bookkeeping 예외는 published=1, 실제 publish 실패는 end 공란/published=0. core 내부 catch 후 정지 발행은 published_stop이다.
9. 미발행·예외도 한 행 마감. writer 오류가 제어 예외 정책을 바꾸지 않도록 noexcept 마감, 유한 버퍼/손실 카운터/drain을 설계한다. 최종 metadata는 flush 뒤 게시한다.
10. 미측정은 공란. accepted/consumed, 종료 카운터, DDS 수신을 기존 CSV에서 만들어내지 않는다.

## 5. 시간 경계 및 분석 차이

- B 기존 `publish_latency_ms`: `drive_publish_ns - cb_start_ns` (**호출 시작**).
- A `callback_to_publish`: `publish_end_ns - cb_start_ns` (**정상 반환**).
- 두 값 모두 별도 명칭으로 유지한다. 발행 Hz도 B는 시작 시각, A는 반환 시각 기반이다.
- B 초기화는 첫 발행 전 별도 구간, warmup은 첫 발행부터 100번째 발행까지다. A warmup은 초기 미발행까지 포함한다. steady 경계는 같아도 warmup 분모는 다르다.
- B 기존 summary는 발행 행만 추려 초과 연속을 세므로 중간 미발행이 연속을 끊지 않는다. A는 미발행/미관측을 끊는다. 정상/stopped 필터 행의 간격은 연속 물리 상태 구간이 아닐 수 있다.
- B >25 판정은 ms double, A는 integer ns 기준이다. 새 계약은 정수 ns 판정을 제안한다.
- 외부 subscriber 수신은 별도 recorder다. B ingress는 센서 취득/DDS 도착이 아니라 subscription 함수 진입이다.

## 6. 최소 변경 파일과 A-05/A-06 분담

| 변경 후보 | 최소 작업 | 검증 |
|---|---|---|
| B node.cpp `Racer`, timer, input lambdas | run ID, 이벤트 producer, snapshot, publish 예외 단계, bounded writer·종료 metadata | 미발행/예외/overflow/flush/강제 종료 |
| B control_core.hpp/cpp `ControlTrace`, 입력 메서드, `control/reset_explicit` | 수용 결과·실소비 키·generation/epoch 진단, core 경계 | 동일 waypoint/거부/nonfinite/raw 전후/reset |
| B test smoke/h3 및 신규 계측 fixture | 실제 /drive 대조, deterministic ON/OFF, 실패 분기 | 기존 H3/수치 회귀 유지 |
| A timing_analyze.py/test | 합의된 소비 역행·epoch·누적 입력 검사 및 두 publish 지표 | A 19개 기존 회귀+실제 B v1 fixture |

A-05의 optional producer/버퍼와 기존 B producer가 중복된다. B 수정안 하나로 결선하고 A가 계약 리뷰하는 안이다. A-06의 deterministic 비교는 B trace ON/OFF 40콜백 결과를 출발점으로 쓰되 writer overflow·전체 ROS ON/OFF·overhead를 추가해야 한다. 기존 시험만으로 A-06 완료라 할 수 없다.

다음 벤치마크는 같은 고정 A/B, K1024/T30, 같은 장애물/seed/입력 시각, 같은 CPU 부하에서 OFF/timing-only/full Profile을 AB/BA 순서로 반복한다. warmup 뒤 같은 표본 수, 계산 단계·publish 시작/반환·Hz·25ms 초과·로그 손실·RSS를 함께 비교한다. 현재 timing ON은 Profile도 켜므로 timing-only 분리를 위한 최소 수정이 먼저 필요하다. p95 +0.5ms 또는 약5% overhead는 A 제안값이며 팀 승인 기준이 아니다.

**합의 전 운영 코드/A 분석기는 변경하지 않았다. 기존 B 로그의 완전한 v1 변환은 불가능하다.**

[A v1 원문](https://github.com/juwjang/ADP/blob/2f56002ca53ffd423a754b405f1e8f0d9cef8fc3/a-followup-20261201/TIMING_DESIGN.md) · [A 실제 분석기](https://github.com/juwjang/ADP/blob/2f56002ca53ffd423a754b405f1e8f0d9cef8fc3/a-followup-20261201/timing_analyze.py) · [B ROS producer](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/ros/adp_mppi_racer/src/node.cpp) · [B 소비 상태 코드](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/src/control_core.cpp)
