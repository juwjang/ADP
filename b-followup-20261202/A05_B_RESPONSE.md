# A-05 B 담당자 회신안

2026-12-03 · 담당 B · **B 제안이며 공동 확정 계약이 아니다. 운영 구현 착수 전 A·팀장 합의 필요**

기준 B `0704effcc3a2f0432502bb065a848e27a5ffd989`, 공식 수치 A `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`. 최신 A 확인 `f62726c8ad748f14db365e64611ca3733ccd165e`. A의 TIMING_DESIGN.md/timing_analyze.py, B TIMING_INTEGRATION.md 및 실제 코드를 참조했다. 별도 첨부로 지정된 handover_noise.md와 A-05 확인항목 3개는 로컬 attachments/Downloads에서 찾지 못해 사용자 지시의 B-1~B-6 및 Git 자료를 기준으로 답한다.

| 항목 | B 회신 |
|---|---|
| B-1 담당/파일 | 승인 제안. 통합·최종 리뷰 책임은 보류 |
| B-2 입력/키 | 수정·세부 제안. 저장·유효성·소비·fault 원인 키 구분 |
| B-3 reset/세대 | 승인 및 세부 제안 |
| B-4 경계/예외 | 승인 제안. 내부 step 실패와 발행 성공 동시 보존 |
| B-5 writer/마감 | 승인 제안 |
| B-6 계측 모드 | 승인 제안. OFF 구현 및 동일성 검증 필요 |

## B-1 담당과 파일

B: ROS 입력/timer 기록, 실제 소비 상태 진단, run_metadata.json/callback_timing.csv/input_events.csv 생산, 유한 버퍼 writer·손실 기록 및 B 시험. 수정 후보는 공식 B node.cpp, control_core.hpp/cpp, 별도 writer와 시험 파일이다. A: 공통 분석기·무결성 검사·내부 MPPI Profile·분석기 fixture. B는 주성호 브랜치, A는 자기 브랜치에서 작업한다. 별도 통합 브랜치 필요 여부, 상호 리뷰 승인자와 최종 통합 책임은 팀장과 합의 전까지 미확정이다.

## B-2 입력과 공통 키

run_id는 프로세스 실행마다 고유하며 callback 키는 (run_id,callback_id), 수신 키는 (run_id,kind,received_seq)다. 종류별 수신 sequence는 모든 수신에서 증가한다. received는 실제 콜백 수신, accepted는 코어의 수용 결과, consumed는 해당 tick 계산에 실제 사용한 수용 버전이다. 최신 수신을 그대로 consumed에 복사하지 않는다.

현재 B API가 모든 수용 결과/키를 반환하는 것은 아니다. 아래는 **도입 제안**이며 현재 CSV에 이미 구현됐다는 뜻이 아니다.

| 경우 | 실제 동작과 기록 제안 |
|---|---|
| 같은 waypoint 재수신 | waypoints가 true로 반환해도 유효 형상/속도가 같으면 활성 데이터와 generation을 유지한다. received/accepted 이벤트는 기록하되 consumed는 기존 실제 프로파일 키를 유지 |
| 유효 속도 갱신 | geometry는 같고 속도가 바뀌면 프로파일과 generation 갱신. 갱신된 키부터 사용 |
| 틀린 길이/비유한 waypoint | false 반환. 활성 데이터 키 보존, received accepted=0 및 reason. 형상 변경은 fault latch도 기록 |
| pose/odom | 현 API는 먼저 저장하고 control에서 유효성/신선도를 검사한다. 저장 완료를 유효 accepted로 단정하지 않는다. ingress 저장 결과와 control 유효성 판정을 분리하고 유효 snapshot에만 consumed 키 부여 |
| 비유한 tracked | 최신 B는 merge/planner 전에 거부하고 fault latch 및 tracked freshness 무효화. 이전 정상 장애물 데이터가 남아도 잘못된 입력을 accepted/consumed로 표시하지 않음 |
| fault 원인 입력 | 별도 fault_input_kind/seq(명칭 합의 필요)로 진단에 사용한 수신 키 연결. accepted=0 입력이 fault 원인이라는 사실을 유효 계산 소비와 혼동하지 않음 |
| 반복 사용 | 새 수용 이벤트가 없으면 동일 consumed 키 재사용, age 증가 |
| raw 누적 | accepted raw 이벤트는 confirmer에 반영한 메시지 상태 갱신. 개별 상자 필터 거부는 메시지 전체 TF validity와 다름. consumed raw 키는 사용한 누적 상태를 마지막 갱신한 이벤트; 개별 후보 전체 계보는 상세 모드 |
| tracked/raw 병합 | 실제 merged snapshot의 tracked/raw 기여 키와 generation을 함께 고정. 새 raw 수신 하나로 tracked 출처를 덮어쓰지 않음 |
| raw 비활성 | 수신 구독 자체와 카운터 정책을 명시하고 비활성 값은 공란/비활성으로 표시. 가짜 sequence=0을 유효 수신 키로 만들지 않음 |
| 미준비/조기 stop | step에 쓰지 않은 입력을 사용했다고 기록하지 않음. 준비·stale 판정에 참조한 키와 계산에 소비한 키가 다르면 역할을 구분 |

tick 진입 시 snapshot을 고정하고 single-threaded executor의 수신/제어 순서에 맞춰 기록한다. 최신값 입력의 소비 키 역행은 허용하지 않는 방향을 제안한다. 기존 A 분석기의 허용 범위와 fixture를 조정해야 하며 다중 executor 지원은 별도 계약이다. raw 필터 통과나 빈 정상 메시지가 외부 TF/Perception validity를 증명하지 않는다.

## B-3 reset / epoch / generation

성공한 명시적 reset만 epoch를 증가시키고 실패는 상태·키·epoch를 보존한다. reset으로 이관한 유효 입력은 기존 수신 시각/키를 유지한다. 수신 sequence는 run 전체에서 연속이며 reset 때 1로 돌아가지 않는다. 새 planner/warm start/observer/기억 초기화와 입력 이관을 구별한다.

track generation은 형상뿐 아니라 속도 프로파일 갱신도 포함한다. raw confirmer의 raw_generation은 해당 track/profile 세대에서 confirmer를 재생성했다는 뜻이며 개별 raw 수신 sequence와 다르다. raw 재생성 전후에 누적 상태의 기여 키를 정확히 연결해야 한다. 최신 B의 거부 tracked 이벤트는 유효 reset heartbeat가 아니다.

현재 raw 활성 reset은 거부한다. 자동 재출발, 운영 reset 서비스, raw validity 정책은 A-05 범위 밖이다.

## B-4 측정 경계와 예외

core 시작/종료, 외부 step 시작/종료, publish 호출 시작/정상 반환, bookkeeping 종료, callback 논리 종료를 각각 측정한다. 내부 A Profile total은 외부 step 및 callback과 중첩되므로 합산하지 않는다. 실제 publish → core.published() 순서를 유지한다. ROS header와 steady ns를 근거 없이 차감하지 않는다.

step 예외 후 core가 0/0 stop을 반환하고 publish가 성공하면 step_status=error와 published=1/published_stop을 함께 남기는 안이다. 실패 step의 정상 반환 시각은 만들어내지 않고 별도 종료/실패 시각 의미를 정한다. publish 전 예외, publish 호출 실패, 정상 반환 후 bookkeeping 예외를 분리한다. publish 정상 반환 후 예외라도 published=1을 보존한다. 미관측 경계는 공란이다. cb_end는 writer 완료가 아닌 논리 종료이며 writer 마감은 metadata로 증명한다.

## B-5 로그 손실과 마감

고정 크기 record·유한 버퍼, 별도 callback/input 카운터, drop 카운터 및 writer 오류를 사용한다. 제어 스레드의 기록 실패가 제어 명령/정지 정책을 바꾸지 않게 한다. 무한 큐나 매 tick 강제 flush는 피한다. 종료 drain/flush 성공과 카운터 확정 뒤 마지막으로 finalized metadata를 게시한다. SIGKILL/손실/미완료 마감은 incomplete다. 0행 setup_error도 독립 실행 결과로 보존한다. writer 실패·overflow·종료 중 실패·머리/꼬리 행 손실을 fixture와 실제 통합 시험으로 검증한다.

## B-6 OFF / timing-only / full Profile

OFF는 파일 경로가 비었는지만으로 정의하지 않는다. 빈 스트림의 상태 검사, callback 시간 측정·진단 투영·문자열/배열 구성·Profile 비용까지 실제 비활성 경로를 검토해야 한다. timing-only는 내부 MPPI Profile 없이 외부 경계만, full Profile은 내부 A 단계까지 기록한다.

동일 입력·noise·주입 시각으로 명령과 observer/release/그룹 상태를 대조한다. A-06은 동일 K/T/입력/CPU 조건의 AB/BA 반복, warmup/steady 분리, publish Hz/25ms 초과·손실·RSS와 함께 비교한다. p95 +0.5ms 또는 약5%는 잠정 제안이며 공식 합격 기준이 아니다.

팀장 진단 중 forced_stop/release 사유와 적용 cap은 seed 2029 분석에도 유용하여 선별 검토를 제안한다. 그룹 knots·전체 장애물 기록은 선택 상세 모드다. footprint, grp_lock_override, vis_cap_auto, gap_close, 외부 GT 패치 채택은 A-05 운영 계측과 분리한다.

## A·팀장에게 전달할 회신

> B-1/B-3~B-6은 위 범위로 승인 제안하며, B-2는 실제 소비 snapshot과 거부·fault 원인 입력을 구분하는 세부안을 제안합니다. 최신 B의 비유한 tracked 거부/freshness 무효화를 반영해야 합니다. A 분석기와 B producer의 키·예외·reset fixture를 공동 리뷰하고 통합 책임/브랜치를 확정해 주세요. 합의 확인 전 운영 계측 구현은 시작하지 않습니다. 이번 문서는 B 회신안이며 팀 전체 승인 또는 구현 완료 기록이 아닙니다.

본 회신은 Git 문서와 공유 파일로 제공한다. 외부 메시지는 자동 발송하지 않는다. 노이즈 시험은 별도 격리 도구·팀장 시험용 SHA를 사용하며 공식 A/B 계측 채택과 연결하지 않는다.
