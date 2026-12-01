# A/B 검토용 · timer 진입부터 /drive 발행까지 측정하는 계약

2026-12-01 · B `3325577bc20257c2d57f977ed04bb8ed22474734`와 A 로컬 `7b7aca3ded08ab3d7af31287ead3c5d15cb18e7e` 기준. v1은 독립 분석기가 읽는 제안 형식이다. B의 trace 개편 후 열 소유권·관측 가능 지점을 확정한다.

## 지금 읽을 수 있는 시간

B의 single-threaded executor에서 wall timer가 steady 초 단위의 `begin`을 얻고 `core_->control(begin)`을 호출한다. 무명령이면 즉시 반환한다. 명령이 있으면 ROS 시각으로 헤더를 채우고 publish → `core_->published` → ms 판독 → trace/profile 쓰기 순이다. 따라서 과거 `callback_ms`는 발행한 행의 timer 진입부터 후처리까지다. 정지 명령도 행에 포함될 수 있다. 발행 전용 지연, 미발행률, 실제 40 Hz 충족 여부는 이 열에서 복원할 수 없다. A의 선택적 `Profile`은 `prepare_ms, sample_ms, rollout_ms, cost_ms, update_ms, final_ms, total_ms`를 내며 total은 결과 객체의 궤적 복사 전 찍힌다. 외부 step 호출의 시작·반환과 내부 프로파일도 경계가 다르다. [B timer와 trace](https://github.com/juwjang/ADP/blob/3325577bc20257c2d57f977ed04bb8ed22474734/c%2B%2B2/ros/adp_mppi_racer/src/node.cpp#L65) · [A run_step](../c++1/cpp/src/mppi_step.cpp) · [기존 측정 범위](../step5-prep-20261201/REPORT.md)

## 시간과 식별자

- 한 실행 디렉터리가 한 프로세스·한 설정의 run이다. `run_id`는 재시작마다 새로 발급한다. 결합 키는 `(run_id,callback_id)`, 입력 키는 `(run_id,kind,received_seq)`다. 한 번의 CLI 호출에서 v1 입력 전체의 ID가 유일해야 한다. 같은 ID가 두 디렉터리에서 발견되거나 같은 입력을 반복 지정하면 해당 ID의 모든 결과에 incomplete와 source를 남기고 JSON·CSV에서 성능 통계를 보류한다. 다른 고유 run은 독립 집계한다. 별도 CLI 호출 사이의 유일성은 기록 생산자가 보장한다.
- C++ 경과 시간은 `steady_clock` 정수 ns, 대응 Python 노드는 `monotonic_ns()`를 제안한다. `clock_domain`은 실제 확인한 단조 시계에 붙인 `steady:<식별자>`다. 호스트·부팅·시계 원점이 같은지 맞춰 본 후 같은 식별자를 쓴다. ROS wall/sim header는 별도 domain이다. 같은 단위나 같은 호스트라는 사실만으로 두 시계를 차감하지 않는다.
- tick 진입 직후 ID를 증가시키고, 모든 정상 반환·조기 반환·예외에 한 행을 마감한다. 제어 알고리즘에 주는 기존 `begin`, 메시지 stamp, publish와 observer 호출 순서는 유지한다. `publish_end_ns`는 로컬 publisher의 정상 반환이다. DDS 전달·구독자 수신은 외부 recorder에서 관측한다. timer의 예정 시각과 실제 executor-ready도 각각 관측 가능한 경우만 채운다.

## v1 파일과 열

파일 세 개를 같은 디렉터리에 둔다. 선택 열의 미관측 값은 CSV 공란이다. 시간은 음이 아닌 int64 ns, ID·카운터는 uint64, 플래그는 0 또는 1이다. `cb_start_ns=0`과 미관측 시각은 구분한다. 스키마에 명시한 선택 열은 전체 생략할 수도 있다. [실행 가능한 예시](fixtures/mixed/run_metadata.json)

| 파일 | 필수 계약 | 선택 정보 및 용도 |
|---|---|---|
| `run_metadata.json` | 정수 `schema_version=1`, `run_id, config_id, clock_domain, writer_status, termination, callback_count, input_counts, log_dropped_count`. 종료 시 독립적으로 센 전체 tick 수, 입력 5종 수신 건수(0 포함), 전체 writer 손실 건수를 남긴다. | 실측 시 A/B 전체 SHA, 이미지 digest, 설정 파일 SHA-256, seed, K/T, 컴파일 옵션, executor/CPU, 로그 모드와 종료 사유를 함께 보관한다. 합성 fixture는 가상 설정 ID를 쓴다. |
| `callback_timing.csv` | `run_id,callback_id,cb_start_ns,cb_end_ns,published,outcome,reason,publish_begin_ns,publish_end_ns`. ID는 1부터 timer 진입순. cb_end는 행 기록 직전 논리 종료, 끝을 못 보았으면 공란. publish 전/후는 메시지 구성 이후 진입과 정상 반환 경계. | `core_start_ns,core_end_ns,step_start_ns,step_end_ns,bookkeeping_end_ns,ready_ns,timer_expected_ns`. 입력마다 `<kind>_seq`와 선택적 `<kind>_ingress_ns`. `geometry_generation,stop,shield,escape_active,publish_error,log_dropped_count`. 선택 `clock_domain`은 run과 같아야 한다. |
| `input_events.csv` | `run_id,kind,received_seq,ingress_ns,clock_domain,accepted`. kind는 `pose,odom,waypoint,tracked,raw`. sequence는 종류별 1부터 수신할 때마다 부여한다. accepted는 해당 입력을 코어가 수용했는지 나타낸다. | `reason,geometry_generation,header_stamp_ns,header_clock_domain`. 수용된 버전 키(accepted_seq)는 accepted=1인 수신 이벤트의 received_seq를 그대로 쓴다. timer 행은 **실제로 사용한 버전**만 참조한다. 거부된 이벤트도 수신 기록에 남긴다. |

**마감과 실행 결과.** writer는 CSV 두 개의 쓰기와 flush를 마치고 독립 카운터를 확정한 다음 최종 메타데이터를 마지막에 게시한다. `writer_status=finalized`만 마감을 증명하며 이 시점부터 세 파일을 고정한다. 실행 결과 `termination`은 `completed`(예정 종료), `setup_error`(준비 실패), `run_error`(실행 중 실패) 중 하나다. 로그 무결성 `ok`는 마감·카운터·행 검사를 통과했다는 뜻이다. 주행 성공과 랩 성적은 별도 관측량이다. 정상 마감된 0행 및 준비 실패 run도 구간별 표본 수 0과 정의할 수 없는 비율 null을 보존한다.

진행 중에는 `writer_status=in_progress`를 쓸 수 있다. `in_progress`, `unfinalized`, `writer_error`, 미등록 값과 마감 필드 누락은 모두 incomplete다. 마감돼 있어도 미등록·미완료 termination이나 손상·누락이 있으면 통계를 보류한다. 마감 필드가 없던 이전 v1 초안도 같은 판정을 받는다. 분석기는 판독 가능한 신원·상태·오류와 callback CSV의 관측 행 수를 남긴다. 행 구문이 중간에서 잘리면 정상 헤더 뒤에서 온전히 읽은 선행 행만 센다. 파일이나 헤더를 읽을 수 없으면 행 수는 미상이다.

raw 비활성은 입력 수 0으로 표현한다. 같은 pose를 여러 콜백에 쓰면 time/seq를 재사용하므로 age가 증가한다. waypoint 내용이 동일해 `waypoints()`가 true로 조기 반환해도 실제 사용 버전과 generation은 종전 값을 가질 수 있다. 속도만 바뀌어도 현재 B는 generation을 올린다. `geometry_generation`이라는 열 이름의 실제 의미는 활성 트랙·속도 프로파일 세대다. raw confirmer는 세대 변경 후 재생성될 수 있다. 단순히 마지막 수신 sequence 다섯 개를 timer 행에 복사하면 이 정보를 잃는다. tracked/raw는 실제 입력 스냅샷에 기여한 버전을 표시한다. 누적 raw 확인에 여러 수신이 관여하면 `raw_seq`는 사용한 confirmer 상태를 마지막으로 갱신한 수신 키이며 개별 장애물 전체의 계보는 별도 상세 모드 대상이다. [B의 수용·세대·합성·제어 분기](https://github.com/juwjang/ADP/blob/3325577bc20257c2d57f977ed04bb8ed22474734/c%2B%2B2/cpp/src/control_core.cpp#L32)

| outcome | published | 기록 조건 |
|---|---|---|
| `published_normal`, `published_stop` | 1 | 정상 반환한 명령. stale/fault로 실제 정지를 낸 경우도 발행 분모에 포함한다. speed=0만으로 stop/shield/escape를 판정하지 않는다. |
| `skipped_not_ready`, `unknown_skip` | 0 | planner/pose/velocity 미준비 등 직접 관측한 사유 또는 unknown. publish 경계는 공란. |
| `publish_error` | 0 | 호출 진입은 기록하고 성공 반환은 공란. 예외 처리 정책은 B 코드가 소유한다. |
| `exception` | 0 또는 1 | 실제 예외와 발생 단계를 reason에 남긴다. publish 정상 반환 후 후처리에서 예외가 나면 published=1이다. core가 내부에서 예외를 잡고 정지 명령을 성공 발행한 경우는 published_stop에 해당한다. |

선택 플래그 `publish_error=1`은 **실제 publish 호출이 실패했다**는 뜻이다. begin은 있어야 하고 정상 반환 end와 bookkeeping_end는 공란이며 published=0이다. 발행 시도 도중 예외를 `outcome=exception`으로 기록해도 같은 규칙이다. 플래그가 있으면 begin이 있으면서 정상 반환하지 않은 경우에만 1이다. 발행 전 예외는 begin/end가 모두 공란, 발행 후 bookkeeping 예외는 published=1에 begin/end가 있고 플래그는 0 또는 공란이다. 실패한 호출에 반환 시각을 합성하지 않는다.

## 분석기가 집계하는 값

| summary의 이름 | 차감 또는 계산 | 분모 |
|---|---|---|
| `callback`, `core`, `step` | 각 경계의 end−start | 해당 경계 쌍이 있는 행. 전체 callback에는 미발행도 포함 |
| `callback_to_publish`, `publish_call` | publish_end−cb_start, publish_end−publish_begin | 정상 반환한 모든 발행. 정지 발행 포함 |
| `<kind>_age`, `<kind>_ingress_to_publish` | cb_start−ingress, publish_end−ingress | 수용·소비 키가 연결되고 시계가 일치하는 입력별 쌍. 후자는 발행 행만 |
| `<kind>_header_to_publish` | publish_end−header_stamp | snapshot 인과성을 통과한 0이 아닌 동일 시계 header와 실제 발행 쌍 |
| `ready_to_publish`, `timer_lateness` | publish_end−ready, max(cb_start−expected,0) | 실제 executor-ready/예정 타이머 시각을 관측한 쌍. 구독 콜백 진입은 ingress |
| `timer_interval`, `publish_interval` | 같은 구간 안의 연속 start 또는 성공 publish_end 간격 | 각각 N−1, Npub−1 (최소 0). 실제 발행 간격은 중간 미발행 시간도 포함 |
| `publish_hz` | (Npub−1)×10⁹/(마지막−최초 publish_end ns) | 발행 2회 이상이고 양의 관측 구간. 그 외 null |
| `unpublished_pct`, outcomes, reasons | 100×미발행 수/전체 timer 실행 수, 상태·사유별 행 수 | 전체 timer 실행. 빈 구간 비율은 null |

각 시간 지표에 유효 `n`, 평균, nearest-rank p50/p95/p99, max(ms), **정수 ns에서 >25,000,000**인 횟수·백분율·최장 연속 횟수를 표시한다. nearest-rank는 정렬 후 1부터 세어 ceil(pN)번째다. 판정 후 ms로 변환한다. 미발행 및 미관측 span은 해당 콜백 지연의 초과 연속을 끊는다. 발행 간격 자체의 연속은 따로 계산한다. 하위 span을 total에 다시 더하지 않는다. 전체 run과 warm-up/steady를 각각 독립 계산한다. 100번째 성공 발행 행까지의 **모든 tick**이 warm-up이다. 그 전 종료되면 steady는 빈 집합이고, 구간을 가로지르는 간격은 all에만 들어간다.

무결성 검사는 run 키, 파일 순서, ID와 최종 카운터(머리·꼬리 손실 포함), 시각 순서, 발행 상태, 입력 수용·참조·시각, writer 손실을 검사한다. 유실·버퍼 초과·불일치·파일 손상은 해당 run을 `incomplete`로 표시한다. 알려진 관측 행 수·누락 ID 범위·drop 수와 오류를 보존하고 그 run의 백분위·연속 통계를 보류한다. ID 차이와 drop 수는 같은 손실일 수 있어 합산하지 않는다. 완료 요약이 없는 비정상 종료는 불완전이다. setup_error로 정상 마감한 0행 run도 보존한다. 다른 clock의 입력과 0/다른 domain header에는 경고와 유효 n을 제공한다. 실제 ready를 관측하지 못한 경우, DDS 손실, header-clock 변환을 확인하지 못한 경우에는 수치를 추정하지 않는다.

소비 입력 스냅샷의 시간 기준은 cb_start다. 단조 시계 ID가 일치하는 모든 소비 입력은 발행 여부와 관계없이 `header ≤ cb_start`를 만족해야 한다. ingress도 그 시계이면 `header ≤ ingress ≤ cb_start`를 검사한다. 비교 가능한 시각의 역전은 run을 incomplete로 만든다. header·ingress는 각각 callback 시계와 일치하는 경계만 차감한다. 예를 들어 ingress의 원점이 달라도 header와 callback의 시계가 확인되면 header의 인과성을 독립 검사한다. header 공란·0·형식 오류·범위 초과·시계 미확인은 header 지표에서 제외한다. 이 경우에도 유효한 로컬 입력과 발행 쌍은 집계할 수 있다.

## CLI와 기존 파일

저장소 루트에서 다음 명령을 실행한다. 출력은 매번 새 디렉터리에 생성한다. 같은 명령에 run 디렉터리·과거 CSV를 여러 개 지정할 수 있다.

```bash
T=$(mktemp -d)
python3 -B a-followup-20261201/timing_analyze.py \
  a-followup-20261201/fixtures/mixed --out "$T/summary"
python3 -B -m unittest discover -v -s a-followup-20261201
```

`summary.json`은 입력별 run/config/source와 진단, 구간별 통계를 포함한다. `summary.csv`는 같은 정보를 source·run·config·scope·field·value로 펴서 필터링할 수 있다. 오류가 있는 run도 기록하고 종료 코드 1을 반환한다. 정상 또는 과거 부분 관측은 0이다. 사용법·출력 경로 오류는 2다.

legacy는 파일당 한 run이다. `run_id` 열이 없거나 전 행이 공란(공백 포함)이면 파일명을 식별자로 쓰고, 명시적 ID가 하나로 일치하면 그 값을 쓴다. 명시적 ID 둘 이상 또는 명시적 ID와 공란의 혼재는 incomplete다. drive 행만 고르기 전에 파일 전체에서 확인한다. UTF-8 및 UTF-8 BOM CSV는 한 번 판독한 동일 헤더와 행으로 검사·집계한다.

기존 trace/profile의 `callback_ms` 및 recorder의 `event=drive` 수신 간격은 원래 Step 5 통계 함수를 재사용한다. legacy에서는 warm-up도 기존처럼 기록된 발행 행/drive 수신 중 첫 100건이다. 과거 파일의 전체 timer 수는 미상이다. recorder가 헤더만 있으면 수신 0건으로 보존한다. 과거 선택형 다중 timestamp CSV는 공동 단조 시계를 확인한 경우에만 `--legacy-clock-domain steady:<식별자>`로 처리한다. 새 스키마의 공란이 있는 CSV는 run 디렉터리로 입력한다. [기존 분석기](../step5-prep-20261201/timing.py) · [fixture 및 실제 로그 대조](VALIDATION.md)

## B에게 필요한 합의와 다음 구현

1. B는 확장 trace의 최종 SHA, timer/입력 콜백 파일 소유권과 trace/timing의 공통 키를 확정한다. B의 기존 trace·parameter dump와 중복 기록할 값은 한 곳에서 제공한다. timing 파일에 skipped 행을 보존하고, trace가 발행 전용이면 키를 통한 부분 결합으로 명시한다.
2. B는 `ControlCore::control`의 실제 분기에서 준비 상태, fault/stale/caught exception, stop/shield/escape와 실제 소비 입력 버전·세대를 읽는 진단 계약을 확정한다. 현재 optional<Drive>만으로 세부 사유를 판별할 수 없다. 입력 수신 경계, core/step 경계와 publish 이후 `published()`의 observer 동작은 그대로 둔다.
3. A-05에서는 optional 계측, 고정 크기 record와 유한 버퍼, 종료 drain, 파일 오류/overflow 누적 카운터와 독립 종료 메타데이터를 구현 대상으로 한다. 제어 스레드에서 매 tick flush·문자열 조립·큰 배열 복사를 피하고, 기록 실패가 기존 제어 정책을 바꾸지 않도록 한다. scope 종료는 예외를 던지지 않게 하고 상세 Profile은 별도 모드로 둔다.
4. A-06에서는 고정 입력·noise·주입 시각으로 계측 ON/OFF 제어 결과를 비교하고 skip/정지/예외·실제 /drive 대응·overflow를 검증한다. 같은 Release·CPU·K/T·부하로 AB/BA replay를 수행해 분포·초과·발행률·로그 손실·RSS를 보고한다. 반복 수와 overhead 허용 기준(계획안 p95 +0.5 ms 또는 약 5%)은 B와 합의 전이다. Python과 비교할 때에도 동일한 시간 경계와 분모가 필요하다.

### 소비 sequence에서 B와 합의할 항목

received는 종류별 수신 순서, accepted는 코어 수용 여부, consumed는 해당 tick이 참조한 수용 이벤트 키다. 같은 입력을 여러 tick에서 참조할 수 있다. 현재 검사는 키 존재·수용·확인 가능한 시각 및 waypoint 세대 일치를 다룬다. 감사의 pose 소비 `2→1` 사례는 현 분석기에서 통과하며, 실제 최신값 사용을 증명하는 결과로 쓸 수 없다.

- pose/odom 등 최신값을 덮어쓰는 입력에서 어떤 분기·조건이 소비 역행을 허용하는지 확정한다.
- 누적 raw/tracked와 병합 결과를 단일 버전, 기여 버전 집합, 마지막 갱신 sequence 중 어떻게 표현할지 정한다.
- reset·입력 generation 변경 시 sequence 연속성, 초기화와 epoch/run 키의 관계를 정한다.
- 동일 입력 재사용 시 같은 키를 유지하는 조건과 여러 tick의 age 해석을 확인한다.
- cb_start 기준 snapshot 계약에 맞춰 B 코드의 어느 지점에서 참조 버전을 고정하는지 확정한다.

이 다섯 항목은 A/B 미합의 상태다. 수신 sequence의 기존 무결성 검사는 유지하며 소비 sequence 전반에 단조 증가 조건을 추가하지 않는다.
