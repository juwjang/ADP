# A 첫 실행 및 커밋 전 결함 수정 검증 · 2026-12-01

## 커밋 전 재검증 결과

F01~F06 수정 후 WSL Python 3.14.4와 기존 `adp_cpp_dev` Python 3.10.12에서 아래 시험을 실행했다. 시험 수는 unittest 메서드 기준이며, 여러 입력 조합을 다루는 subTest는 별도로 가산하지 않는다. 수정 전 WSL에서 같은 새 시험을 먼저 실행했을 때 L 메서드 11개가 통과하고 F 메서드 8개가 모두 실패하거나 기대한 출력을 얻지 못했다.

| 환경 | L01~L11 | F01~F06 | 전체 PASS / FAIL / SKIP | 별도 실제 profile 대조 |
|---|---:|---:|---:|---|
| WSL | 11/11 | 8/8 | 19 / 0 / 0 | 원본 4/4, BOM 사본 4/4 일치 |
| 기존 개발 컨테이너 | 11/11 | 8/8 | 19 / 0 / 0 | 원본 4/4, BOM 사본 4/4 일치 |

| 결함과 최초 감사 반례 | 수정 후 기대값과 관측 결과 |
|---|---|
| F01 · 서로 다른 run의 drive 각 1건, 사이 25 ms에서 40 Hz 출력 | `incomplete`, 관측 2행, legacy 통계 없음. 공란+명시 ID와 두 명시 ID 모두 거부했다. 동일 ID 또는 전부 공란이면 기존 단일 파일 통계를 보존했다. callback 형식에도 같은 검사를 적용했다. |
| F02 · 진행 중인데 카운터만 맞으면 ok 출력 | `writer_status=finalized`와 등록된 최종 실행 결과를 각각 확인했다. in_progress/unfinalized/writer_error/미등록·누락은 incomplete, 1행 관측 보존, 공식 통계 없음. 마감된 setup_error 0행·completed 0행·run_error 1행은 각각 원래 종료 결과와 함께 ok. 기대 2행 중 1행만 있는 마감 로그는 누락 1로 incomplete. 파일 끝이 잘린 진행 중 로그에서도 앞의 온전한 1행과 오류를 보존했다. |
| F03 · 다른 ingress 시계, cb_start=100, header=109, publish_end=110 ns에서 1 ns 지연 출력 | 동일 callback 시계의 미래 header는 발행·미발행 모두 incomplete, 통계 없음. ingress=90과 동일 시계에서 header=91은 거부, header=90은 20 ns. ingress 시계만 다르고 header=cb_start=100이면 10 ns. 공란·0·NaN·음수·범위 밖·시계 미확인 header는 표본 0, 유효 ingress→publish는 표본 1. |
| F04 · BOM이 붙은 첫 열의 recorder/profile 지표가 사라짐 | recorder는 drive 2행, 간격 n=1, 평균 25 ms, 40 Hz. profile은 n=2, 평균 25.5 ms, p50=25 ms, p99=26 ms, 초과 1건. BOM 유무에 따라 달라지는 필드 없이 Step 5 원본 기준과 일치했다. |
| F05 · 두 디렉터리의 같은 v1 ID가 모두 ok | 충돌한 양쪽 모두 incomplete, 관측 1행씩 보존, JSON·CSV 모두 구간 통계 없음. 같은 배치의 고유 ID는 정상, CLI 종료 코드 1. 수정한 L07은 서로 다른 ID 두 개에서 입력 sequence 1을 각각 재사용했고 age가 각각 20·70 ns였다. 각 run의 timer/발행 간격 n=0, Hz=null, 최장 초과 1이었다. |
| F06 · exception + publish_error=1에 publish_begin이 없어도 통과 | 호출 시작 없는 실패는 incomplete. 실제 진입 후 실패한 두 표현(exception/publish_error)은 published=0, publish_call n=0. 반환 시각·후처리 종료·발행 성공 또는 오류 플래그 모순은 거부했다. 정상 반환 뒤 bookkeeping 예외는 published=1, publish_call n=1이었다. |

WSL에서 저장소 루트를 기준으로 실행한 명령이다. 컨테이너는 기존 bind mount에서 같은 파일을 읽는다.

```bash
python3 -B -m unittest discover -v -s a-followup-20261201
docker exec -w /home/misys/ADP adp_cpp_dev python3 -B -m unittest discover -v -s a-followup-20261201
```

**실제 로그 호환성.** 두 환경 모두 원본 OFF/Y/params-off/params-y 161/163/162/163행(총 649행)의 all·warmup·steady 객체 전체를 기존 Step 5 출력과 비교했다. 같은 원본에 BOM만 붙인 임시 사본도 각각 같은 객체가 나왔다. all p95는 순서대로 0.487722 / 0.443072 / 0.678103 / 1.304500 ms였다. 이는 보존된 smoke의 후처리 포함 callback_ms다. 다음 명령은 WSL에서 실행한다. 컨테이너 대조 시 첫 줄을 `docker exec -i -w /home/misys/ADP adp_cpp_dev python3 -B - <<'PY'`로 바꾸고 같은 본문을 전달한다.

```bash
python3 -B - <<'PY'
import codecs
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

sys.path.insert(0, "a-followup-20261201")
from timing_analyze import analyze
from timing import summarize

evidence = Path.home() / "shared_dir/adp-joint-20261201/evidence/ros"
with TemporaryDirectory() as temp:
    for mode, count in (("off", 161), ("y", 163), ("params-off", 162), ("params-y", 163)):
        source = evidence / mode / "callback.csv"
        raw = source.read_bytes()
        assert not raw.startswith(codecs.BOM_UTF8)
        copy = Path(temp) / (mode + ".csv")
        copy.write_bytes(codecs.BOM_UTF8 + raw)
        old = summarize(source, 100)
        for path in (source, copy):
            new = analyze(path)
            assert new["integrity"] == "legacy_partial" and not new["errors"]
            assert new["observed_rows"] == count and new["legacy"] == old
            assert new["legacy"]["all"]["callback_through_bookkeeping"]["n"] == count
        print(mode, count, old["all"]["callback_through_bookkeeping"]["p95_ms"], "plain/BOM PASS")
PY
```

**범위와 증거.** 이번 v1 fixture의 메타데이터 SHA-256은 `cce9f6f35c496f1585d675893fa9dbf703cbdbcec72b9d1a2792add2af61056f`이다. 두 CSV의 지문은 아래 최초 기록과 같다. 동일한 절대 입력 경로로 재실행한 WSL 요약의 현재 지문은 JSON `7c34a5a0cfe2935609c6ca132057ebefe5749b762f8790facecbc816aa5c3c10`, CSV `9afda5bd8a441b66c98f29371da4a013eb8af1cea13ad7251d15181c8157f899`이다. 실제 B 입력 버전을 확인하는 시험은 아직 없다. 별도 합성 pose 소비 `2→2→1`은 현 분석기에서 ok, age 표본 3개였다. 재사용·역행 판정, reset·세대와 누적 입력 및 snapshot 확정은 B 협의가 필요하다.

수정 착수와 종료 시점의 A/B 전체 SHA는 아래 A-00 표의 로컬 A·원격 A·원격 B와 동일하다. B 로컬 검토본은 같은 SHA의 detached b2다. 이번에는 `git ls-remote --heads origin refs/heads/이주환 refs/heads/주성호`로 직접 조회했다. 추적 파일·staged diff는 비어 있고 기존 사용자 인계서의 지문도 일치했다. 로컬 A가 원격보다 2커밋 뒤이며, 들어오는 추가 경로 1개와 미추적 11개의 경로 충돌은 0건이다. 형상 의견서 SHA-256은 수정 전후 `5fb7c5b94976147c74eb76ce2f4d328b62fc47467fd8d3753141735fd75bd497`이다.

## 최초 실행 당시의 검증 기록

아래의 L01~L11 결과, 구버전 fixture와 임시 summary 지문은 최초 실행 시점의 증거다. 감사 후 현재 결과는 위 표를 따른다.

## A-00 · 착수 상태와 보존 자료

두 Windows 원본 전체(계획서 1–15절 및 인수인계 전 항목)와 원격 정정판을 읽었다. 작업 디렉터리는 WSL2 `/home/leejuwhan/projects/ADP`다. 최초 `git status --short --branch --untracked-files=all`은 로컬 추적 참조 기준 동기 상태였고 기존 미추적 파일은 `c++1/PHASE2_HANDOFF_TO_B.md` 한 개였다. 추적 파일·index 변경은 없었다.

원격 조회의 첫 시도는 샌드박스 DNS에서 실패했다. 실제 GitHub에 `git ls-remote --heads origin`을 수행하고 `git fetch --no-tags origin`으로 추적 참조를 갱신했다. 로컬 브랜치와 작업 트리에 병합하지 않았다. `git log HEAD..origin/이주환`, `git diff --name-status HEAD..origin/이주환`, `git rev-list --left-right --count HEAD...origin/이주환`과 merge-base를 확인했다.

| 기준 | 전체 SHA / 판단 |
|---|---|
| 로컬 이주환 / Step 5 준비 | `7b7aca3ded08ab3d7af31287ead3c5d15cb18e7e`, 원격과의 공통 조상 |
| 원격 이주환 | `d032f76a2c308f5eddf8fbf236aadef2d489d73a`. 로컬 선행 0, 원격 선행 2. 중간 `9644ab5` 이후 정정됐고 최종 차이는 `A c++1/leader_request_20261201/REQUEST_A.md` 한 건 |
| 원격 주성호 / B 결선 조사 | `3325577bc20257c2d57f977ed04bb8ed22474734`. `NodeConfig`의 grp_merge/grp_ramp_k/grp_pair_w를 node가 선언하고 ControlCore가 GroupPlanner options로 전달 |
| 원격 main / 양철명 (조회) | `5e6524d68b02258376d27fd692e8523eabc5c957` / `d8e900ac20329018af90add81f926d582466c60a` |
| 과거 Phase 1 A / B | `f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029` / `1648c8bef7032cfe56c3152f4c86f2842333637b` |
| 과거 Phase 2 A / B | `80ad37c9aa0b9e618c76e59eeefcb6db3750082c` / `3325577bc20257c2d57f977ed04bb8ed22474734` |
| A 코어의 동일성 | `git rev-parse <commit>:c++1/cpp` 결과가 Phase 2 A·로컬 A·원격 A 모두 트리 `b43f901f35e23470b4c90585cb695fa5345e6805` |

`docker inspect` 결과 기존 `adp_cpp_dev`는 running, 설정 이미지 `misys:forza_full`, 이미지 ID `sha256:81005880a61c87514fd3b09ea4e651675a951ca442314ecbb9fc1f4bba4f34a5`다. 컨테이너에서는 repo가 `/home/misys/ADP`, shared가 `/home/misys/shared_dir`다. 호스트 shared는 `/home/leejuwhan/shared_dir`. 현재 상태를 읽고 분석기만 실행했다. `adp-joint-20261201/{a1,b1,a2,b2}` 네 detached worktree의 porcelain 출력이 모두 비어 있었다. 보존 폴더 `adp-joint-20261201/evidence`, `adp-step5-prep-20261201` 및 컨테이너의 `/tmp/adp-{off-eNM27s,phase2verify-Fvn0se,gaps-Bp8axN}`이 존재한다.

| 입력 / 보존 목록 | SHA-256 및 확인 범위 |
|---|---|
| Downloads 계획서 | `a2f6cd77b76469ce3c3a0fbca55de8a941dd110cbcc5ce2e954c1f69a7d00412` |
| Downloads 인수인계 | `abe6bab4b73f558142a8af5fd40a1a43b110b47405c8cd2e7724a079ec9c4a83` |
| 기존 미추적 인계서 | `3de42445798268f768c51aa7e6848523fb4594b5a1b8e877e718424416de1b6f` (착수·종료 대조) |
| Step 4 `evidence/logs.sha256` | `66c80c4613b7f16e71510ccb5281604f6d4974d544df601bc28a451ff1c17900`. 원래 디렉터리에서 `sha256sum --check --quiet logs.sha256`, 41개 일치 |
| Step 4 `evidence/payloads.sha256` | `35e65405596187a96f9da6b85c001c90900b5b87b559b045b322815969bdf85f`. 544개 항목 목록의 지문을 확인했다. 전체 수치 payload 재비교는 이전 감사 사용 |
| Step 5 `evidence.sha256` | `cf9973bbfa71475d7f49a2fc9866e6488761d1fe3875ec2903d3d5357c957120`. 컨테이너의 기존 증거 루트에서 23개 모두 일치 |
| Step 5 `gaps/raw.sha256` | `30791a1c4a79572ab9beefb3dbf1508f065f79a8c1d6e934f903150c755b4b68`. 기존 36개 원시 파일 목록. 이번에 벤치 재실행·재생성 없음 |

## 증거의 구분

기존 A 독립 Release 178/178, A/B 공동 Release 188/188, 공식 OFF 64프레임·6,706필드·242,016,284바이트 일치, 실제 Y/Y+clip 모드별 39콜백과 최대 유한 절대오차 9.094947017729282e−13, H3 ControlCore 15조합은 기존 결과다. Berlin 기하는 유효 waypoint 488개, 48.783921070650806 m, 최대 절대오차 약 5.55e−17이다. 이번에 이 빌드·회귀·기하 계산을 반복하지 않았다. [A 인계](../c++1/HANDOVER_CURRENT.md) · [공동 검증](../joint-verification-20261201/REPORT.md) · [Step 5 감사](../step5-prep-20261201/AUDIT.md)

팀장 설정 C의 9/16 완주, 벽 충돌 6건·정지 1건, callback_ms p50 8.3/p95 14.5 ms는 A `80ad37c`와 팀장 B 사본의 과거 보고다. 이 요청에서는 최신 B와의 Berlin 성능, 40 Hz, Python 대비 속도비, GT 미사용을 판정할 자료가 새로 생기지 않았다.

## A-04 · 실행한 시험

저장소 루트에서 호스트 Python 3.14.4 및 기존 컨테이너 Python 3.10.12로 실행했다.

```bash
python3 -B -m unittest discover -v -s a-followup-20261201
docker exec -w /home/misys/ADP adp_cpp_dev python3 -B -m unittest discover -v -s a-followup-20261201
```

| 사례 | 실제 확인 내용 | 판정 |
|---|---|---|
| L01 | 빈 run, 0·1·3회 발행. 미발행 수, 간격 n, 정의되지 않는 Hz/null | PASS |
| L02 | 24,999,999 / 25,000,000 / 25,000,001 ns 중 마지막 1회만 초과(33.333333%) | PASS |
| L03 | 1…100 ms에서 평균 50.5, p50/p95/p99/max = 50/95/99/100 | PASS |
| L04 | 합성 6 tick 중 정상 2, 정지 1, 미준비 1, 발행 오류 1, 예외 1. 발행 3/6, core 5쌍, step 2쌍, pose age 4쌍, pose→발행 3쌍. 발행 후 예외도 성공 반환은 보존 | PASS |
| L05 | 미발행의 빈 publish span은 n=0, 논리 종료 없는 행은 전체 tick에 남고 duration 분모만 감소 | PASS |
| L06 | NaN·음수·역전 시각, 중복/역순 ID, 닫히지 않은 정상 span, 없는 입력·거부 입력 참조 차단 | PASS |
| L07 | 두 run의 간격/연속 초과 독립, JSON 및 CSV 분모 일치, 기존 출력 디렉터리 재사용 거부 | PASS |
| L08 | 100번째 성공 발행 전 미발행도 warm-up, 경계 직후 미발행은 steady. 100회 미달·정확히 도달·초과 | PASS |
| L09 | 머리·중간·꼬리 누락, drop/overflow, 누락 파일·입력 꼬리, writer 오류는 incomplete, 0행 setup_error는 보존 | PASS |
| L10 | 기존 trace와 drive recorder 통계 일치, 헤더 전용 입력, 확인된 동일 시계의 기존 선택 열, 혼합 시계 거부 | PASS |
| L11 | 다른 boot/ROS 시계와 0 header 제외, 실제 동일 시계에서만 ingress/header 차감 | PASS |

합성 fixture의 신규 CSV와 메타 SHA-256은 각각 `callback_timing.csv=e591031ad33f5b0447e781f084e951675bb0e95af57107881b34adb54542ad09`, `input_events.csv=4e54de1bf2ca222c281cb338804e0f706ce84ca5e065b2fb35002aa86e608a94`, `run_metadata.json=b9575c09f6c7b290786c0ffacfbb6c885dcb8262891255b5a9cf2b5f49acc11a`다.

## 실제 보존 로그 호환성

기존 Step 5 도구가 읽었던 Step 4 OFF smoke 원본을 포함해 4개 profile을 분석했다. 각 파일에서 새 JSON의 `legacy` 객체와 기존 `timing.py` CLI 출력을 JSON으로 읽어 전체 구조와 수치를 직접 비교했다. **4/4 일치, 입력 649행**. 아래 p95는 all의 후처리 포함 callback_ms이며 단위는 ms다.

| `adp-joint-20261201/evidence/ros/` 하위 경로 | all / warm-up / steady 행 | p95 | SHA-256 |
|---|---:|---:|---|
| `off/callback.csv` | 161 / 100 / 61 | 0.487722 | `1301eb4c7b812b40f87b3425997b938d463eab1376d2059f35e1510aa54a6f38` |
| `y/callback.csv` | 163 / 100 / 63 | 0.443072 | `0d360fd25d47efaa16366f7c63378f12b2201d5c666d5bf45c9e338a0612a9db` |
| `params-off/callback.csv` | 162 / 100 / 62 | 0.678103 | `4c0b5002b6958a5683fdf0db70ba45297516728574d39467f6019387707639b2` |
| `params-y/callback.csv` | 163 / 100 / 63 | 1.304500 | `197104dcc5622efe814b93c35c04190669f12a8e18e145f3cab9d5f477da0f86` |

보존 Step 5 `no-input-check/events.csv`(SHA-256 `080b505f03028e7c02de2c99e679585d8310a778c7deffeb6ae90731bbe80c48`)는 헤더만 있다. 동반 `run.json`은 `setup_error`, `launch_ns=null`이다. 기존 도구는 빈 입력 예외를 내며, 새 분석기는 이 경우 drive_receipts=0을 명시한다. 양성 recorder의 수신률은 L10의 합성 drive 2건(간격 25 ms, 40 Hz)에서 기존 출력과 일치했다. 실제 주행 수신률 측정은 미실행이다.

다음은 WSL에서 같은 입력으로 두 요약을 생성하는 명령이다. 날짜·시각은 분석값에 넣지 않으며 source 경로는 결과에 포함한다.

```bash
KIT="$PWD/a-followup-20261201"
E=/home/leejuwhan/shared_dir/adp-joint-20261201/evidence/ros
D=/home/leejuwhan/shared_dir/adp-step5-prep-20261201
T=$(mktemp -d)
python3 -B "$KIT/timing_analyze.py" "$KIT/fixtures/mixed" \
  "$E/off/callback.csv" "$E/y/callback.csv" "$E/params-off/callback.csv" "$E/params-y/callback.csv" \
  "$D/no-input-check/events.csv" --out "$T/summary"
```

이번 WSL 출력 경로는 `/tmp/adp-a-followup-2m4p3w4l/summary/`다. summary.json SHA-256은 `921da249a2816731c1cc71b2378f20c66f7faf7adcacbb0b5d8f554b546fcef0`, summary.csv는 `5fdb88aeb1b9fa3500efcbd39b1a73a74bf50bb507166638a7f2108a4a5af13d`다. 임시 출력은 Git 반영 대상에서 제외한다.

최종 CLI로 새 임시 경로에 재생성한 두 파일이 위 출력과 바이트 단위로 일치했다. 메타데이터 없는 run을 정상 입력과 함께 전달했을 때 정상 결과와 불완전 run의 오류가 모두 남고 종료 코드는 1이었다. 신규 파일 10개의 인벤토리, Markdown 로컬 링크, Bash 블록 구문, Python 구문을 확인했다. 마지막 `git diff --exit-code`와 `git diff --cached --exit-code`는 모두 종료 코드 0이었다.

## 미실행과 인수 상태

A-01은 설치 소스와 SIM 설정 대조, A-02는 의견서 작성, A-03은 계약 초안, A-04는 분석기 독립 검증, A-07은 CMake·패키지·기존 빌드 로그 대조까지다. 팀장 전달 및 B 합의는 후속 대외 작업이다. A-05 운영 연결, A-06 계측 오버헤드·ROS 회귀, A-08 Berlin 폐루프 및 튜닝, A-09 새 컨테이너 설치는 이번 범위 밖이다. 건드리지 않은 기존 코드의 단위 시험을 이번 실행의 신규 PASS 수에 더하지 않았다. [다음 담당과 반영 대상](HANDOFF.md)
