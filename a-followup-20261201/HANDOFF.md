# 팀장·B 인계 · 담당 A 2차 추가 작업 첫 실행

2026-12-01 · 계획서 13절의 A-00~04 및 A-07 인계본. 커밋 전 감사의 F01~F06을 수정하고 독립 분석기 회귀를 마쳤다.

| 작업 | 이번 결과 | 인수 시 판단할 사항 |
|---|---|---|
| A-00 | 원격 실조회와 fetch 완료. 로컬 A는 원격보다 2커밋 뒤, 최종 차이는 정정 요청서 하나. B는 계획 기준과 일치. 과거 4개 worktree와 미추적 인계서 보존 | A 브랜치 동기화는 사용자 판단. 기존 코어 트리가 세 기준에서 동일해 이번 작업에는 병합이 필요하지 않았다. [전체 SHA와 보존 근거](VALIDATION.md) |
| A-01·02 | 설치 launch → 차량 설정 → Gym scan → TTC와 GJK → A 벽 비용까지 대조. 벽 판정 유효 길이 0.33020 m, 반폭 0.1016 m, LiDAR 전방 0.27 m. 국소 횡 돌출 비용과 네 모서리 개별 투영을 오프라인으로 비교하는 의견서 작성 | 12/7까지 팀장 검토용. 기존 1/4 대 2/4와 step 부하 증가는 팀장 사본에서의 소표본 결과. 형상 구현 승인은 별도. [형상 근거와 대안](FOOTPRINT_REVIEW.md) |
| A-03 | timer 모든 실행과 발행 성공·실패, stop, 소비 입력 sequence·세대, 서로 다른 시계, 분모·오버플로 정책 정의 | v1 초안에서 writer 마감과 실행 종료를 분리했다. B의 생산 지점·소비 버전·파일 소유권은 합의 대기다. [계측 계약과 B 질문](TIMING_DESIGN.md) |
| A-04 | v1 run 및 과거 CSV용 Python 분석기, 합성 fixture, L01~L11 11개와 F01~F06 8개. WSL·기존 컨테이너 각각 19 PASS / 0 FAIL / 0 SKIP. 과거 profile 4개 649행 및 BOM 사본의 전체 통계 일치 | 실제 B 출력으로 얻은 v1 로그와 계측 비용은 A-05 다음에 확인. [시험별 결과](VALIDATION.md) |
| A-07 | 운영/시험별 apt·Python·ROS overlay 의존성, 재현 명령, A 담당 함수·기여 자료를 정리 | 기존 이미지에서 버전과 과거 빌드 증거 확인. 함수별 담당 주석은 기존 소스에 미반영. 새 이미지 설치는 팀장 스크립트 완성 후. [빌드 전달 자료](BUILD_DEPENDENCIES.md) |

### 반영 대상으로 검토할 신규 파일 10개

모두 `a-followup-20261201/` 아래에 있으며 아직 미추적이다.

```text
BUILD_DEPENDENCIES.md
FOOTPRINT_REVIEW.md
HANDOFF.md
TIMING_DESIGN.md
VALIDATION.md
timing_analyze.py
test_timing_analyze.py
fixtures/mixed/run_metadata.json
fixtures/mixed/callback_timing.csv
fixtures/mixed/input_events.csv
```

작업 전부터 있던 `c++1/PHASE2_HANDOFF_TO_B.md`는 위 목록에 속하지 않는다. 기존 추적 파일과 index의 diff는 모두 비어 있다. 최초 A-00에서 원격 추적 참조를 갱신했다. 이번 수정에서는 ls-remote로 원격을 읽었으며 Git 반영은 사용자 검토 대상으로 남겼다.

### 인계 순서

1. A가 팀장에게 [형상 의견](FOOTPRINT_REVIEW.md)과 [빌드 입력](BUILD_DEPENDENCIES.md)을 전달한다. 팀장은 과거 차량 설정·scan 또는 재현 입력이 있는지, 향후 오프라인 비교를 진행할지 결정한다.
2. B가 trace 확장 및 노드 변경을 마친 뒤 전체 SHA와 소유 파일을 공유한다. A/B는 trace ↔ timing 키, 최종 마감 메타데이터, 실제 발행 오류 경계를 확인한다. 최신값 입력의 소비 역행, 누적 raw/tracked 버전, reset·generation, 동일 입력 재사용, snapshot 고정 시점을 합의한다. 현재 pose 소비 2→1은 허용되므로 A/B가 그 의미를 검증해야 한다. 미발행 사유·누락 기록·구현 및 검토 브랜치도 확정한다. 합의 후 A-05 지시로 진행한다.
3. A-06에서 결정적 replay, 정지/예외 실제 발행, 계측 ON/OFF 회귀와 overhead를 검증한다. 별도로 B가 전체 노드 차등·H3 실제 정지·reset/escape·부하를, 팀장이 noisy sensor/PF 기반 TF를 인수한 후 팀이 A-08을 진행한다. 운영 성능은 그때 측정한다.
4. 팀장 최종 설치 스크립트와 README가 제공되면 각자 별도 새 컨테이너에서 A-09를 수행한다. 이번 문서는 전달용 자료이며 B 합의나 외부 발송을 완료한 기록은 아니다.
