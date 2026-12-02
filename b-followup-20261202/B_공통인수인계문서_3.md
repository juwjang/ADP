# 공통 인수인계 3 · 운영 설정 합성 부하 및 보존 CSV 분석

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

## 1. 시험 조건과 결과의 출처

기존 B 부하 CSV를 이번에 재분석했다. 신규 ROS 부하·Berlin 주행·최적화는 실행하지 않았다. 모든 CSV 지문이 기존 acceptance_results.json과 일치하고 기존 timing_summary.py의 all/initialization/warmup/steady/normal/stopped 객체를 재계산해 4조건 모두 정확히 일치했다.

| 조건 | 실제 설정/제약 |
|---|---|
| 제어 | K1024/T30/40Hz, seed2026, ST substeps2, 실제 운영 RNG |
| 설정 | A Step5 p2_y.yaml, grp_cl_w=50. 팀장 C의 300/cl_thr=.20과 다름 |
| 입력 | 원형 합성 waypoint, 고정 pose/odom, 장애물0/1/3/5 raw+tracked; 센서 send 루프가 spin_once(.025)와 함께 실행 |
| 길이 | 정상 입력60/60/90/150초 후 속도 갱신·stale/recovery 시험. 조건별 새 프로세스·직렬 실행 |
| 로그 | timing_path·detail_log_path·report_enabled 및 기존 profile_path ON. log_path는 기본 빈 값 |
| 실행 | SingleThreadedExecutor, ROS domain71/localhost, OPENBLAS_NUM_THREADS=1 |
| 환경 | Intel Core Ultra7 155H, WSL2 가상 CPU22개. 이번 lscpu 조회이며 시험 당시 전체 호스트 부하 기록은 없음 |
| 빌드 | 컨테이너 Ubuntu22.04.4, GCC9.5.0/CMake3.22.1, Release -O3 -DNDEBUG, 타깃 -fno-fast-math -ffp-contract=off |

현재 컨테이너 이미지 ID는 `sha256:e59f36ceb44b61eb8ca81d164a518b5466ffbfb43c8290ac0679c870a36520cc`다. A가 사용한 다른 컨테이너 이미지 지문과 혼동하지 않는다. 현재 환경 조회는 과거 실행 중 CPU 격리/온도/스케줄링을 소급 입증하지 않는다.

## 2. 보존된 발행 결과

steady는 첫100개 발행 뒤이며 정지 구간도 포함한다. 지연은 callback 진입→publish **시작**, Hz도 시작 시각 기준이다. 정상 반환·subscriber 수신과 다르다. p50/p95/p99는 nearest-rank, 단위 ms다.

| 장애물 | 전체 시도/발행/미발행 | steady 발행 | p50 | p95 | p99 | max | >25ms | Hz | peak RSS KiB |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 2573/2536/37 | 2436 | 13.515 | 19.238 | 24.131 | 52.308 | 21/2436 | 40.011 | 29904 |
| 1 | 2509/2472/37 | 2372 | 20.218 | 27.954 | 47.713 | 109.105 | 249/2372 | 38.978 | 31596 |
| 3 | 2855/2817/38 | 2717 | 32.065 | 38.581 | 44.092 | 63.244 | 2696/2717 | 30.202 | 34652 |
| 5 | 3394/3356/38 | 3256 | 44.141 | 53.928 | 62.496 | 93.957 | 3245/3256 | 21.888 | 37384 |

전체 합계는 **11,331회 시도 / 11,181회 발행 / 150회 미발행**이다. 미발행 이유는 not_ready다. 이는 관측 수이며 운영 성공 판정이 아니다.

**40Hz/25ms 인수 미충족.** 0개도 최대52ms 및 deadline 초과가 있으므로 평균 Hz만으로 실시간 마감 보장을 주장하지 않는다. 3/5개 조건은 특히 빈번히 초과한다.

## 3. 구간별 분모와 입력 age

B 기존 initialization은 첫 발행 이전, warmup은 첫 발행~100번째 발행, steady는 그 이후다. A v1 warmup은 초기화 미발행까지 포함하므로 같은 이름으로 직접 비교하지 않는다. normal/stopped는 전체 실행에서 필터링한 집합이며 연속된 주행 구간이라는 뜻은 아니다.

| 장애물 | initialization 시도 | warmup 시도/발행 | steady 시도/발행 | all normal | all stopped | steady pose age p95/p99(ms) | steady odom age p95/p99(ms) |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 37 | 100/100 | 2436/2436 | 2492 | 44 | 16.667/441.504 | 16.828/442.597 |
| 1 | 37 | 100/100 | 2372/2372 | 2428 | 44 | 29.876/457.466 | 29.953/455.575 |
| 3 | 38 | 100/100 | 2717/2717 | 2799 | 18 | 0.283/24.474 | 0.237/23.310 |
| 5 | 38 | 100/100 | 3256/3256 | 3345 | 11 | 0.302/1.385 | 0.255/0.839 |

입력 age는 **마지막 수신 callback 기준**이다. accepted/consumed 키가 없으므로 실제 사용한 입력 age라고 단정하지 않는다. stale 구간을 포함해 큰 age가 발생하며 이를 숨기기 위해 제외하지 않았다. raw/tracked/waypoint age와 ingress→publish 전체 분위수는 원 요약 JSON에 보존되어 있다.

## 4. 이번 재계산: 단계 분포

아래는 첫100개 발행 이후 **status=normal** 행의 p95(ms)다. normal 표본 수는 0/1/3/5개 각각2392/2328/2699/3245다. steady 전체 결과와 분모가 다르다. 전체·warmup·steady·steady_normal·stopped의 각 span n/mean/p50/p95/p99/max/초과수는 performance_reanalysis.json에 있다.

| 단계 p95(ms) | 0개 | 1개 | 3개 | 5개 |
|---|---:|---:|---:|---:|
| profile_prepare | 0.0050 | 0.0557 | 0.1394 | 0.2694 |
| profile_sample | 2.1799 | 2.6262 | 2.6270 | 2.7697 |
| profile_rollout | 5.1940 | 6.3701 | 5.8040 | 6.3522 |
| profile_cost | 12.1030 | 19.5141 | 30.4899 | 45.2797 |
| profile_update | 0.1284 | 0.1463 | 0.1162 | 0.1203 |
| profile_final | 0.0362 | 0.0745 | 0.0967 | 0.1183 |
| profile_total | 18.8106 | 27.1104 | 37.8305 | 52.7996 |
| external_step | 19.2588 | 28.1064 | 38.5632 | 53.8620 |
| post_until_trace | 0.0065 | 0.0086 | 0.0078 | 0.0088 |
| publish_call | 0.5963 | 0.4052 | 0.3785 | 0.4018 |
| callback_to_publish_begin | 19.2912 | 28.1693 | 38.5841 | 53.9278 |
| callback_to_publish_end | 19.5250 | 28.4838 | 38.8312 | 54.2634 |
| callback | 19.5768 | 28.6529 | 38.8929 | 54.4569 |
| after_publish_to_pre_row | 0.0705 | 0.0834 | 0.0876 | 0.0834 |
| row_construction | 0.0316 | 0.0320 | 0.0288 | 0.0317 |
| pre_step_mixed | 0.0661 | 0.0623 | 0.0612 | 0.0569 |

### 실제 측정 경계

| span | 의미/한계 |
|---|---|
| prepare | A 투영·GroupPlanner::plan·shift 포함. group 독립 span 아님 |
| sample | 측면 기억/곡률/noise/PP 후보 생성 포함. RNG만의 시간 아님 |
| rollout | 후보 rollout |
| cost | stage_costs·smoothness·후보 합산. 개별 비용/그룹 interpolation 분리 불가 |
| update | weights·가중 평균 제어 |
| final | 최종 rollout·비용·TTC·shield speed |
| Profile total | A 결과 trajectory 복사 전 기록 |
| external_step | B의 planner_->step 진입→정상 반환. 내부 total과 경계가 다름 |
| post_until_trace | step 반환→post_end trace. emit/observer 및 control 완전 반환은 제외 |
| callback | timer 첫 시각→row 문자열 구성 직후. 실제 함수 반환 뒤 스케줄링 제외 |
| after_publish_to_pre_row | publish 반환 뒤 observer·기존 log/profile/detail/report 처리 포함; 순수 파일 I/O 아님 |
| row_construction | 문자열 조립·pending 대입 구간. 이전 행 디스크 쓰기는 다음 callback 시작에 포함 |
| pre_step_mixed | 이전 timing 행 쓰기+코어 준비/observer/prediction 혼합. prediction 독립 시간 아님 |

각 단계의 백분위는 서로 다른 행에서 나올 수 있으므로 p95들을 더하지 않는다. Profile과 외부 step, callback은 중첩 범위다. input received→ready는 입력 함수 처리 시간이며 이번 JSON에서는 동일 seq를 중복 제거했지만 timer 사이 덮어써진 입력은 없다. 원시 입력 이벤트 전체 분포로 해석할 수 없다.

## 5. 병목에 관한 판단

현재 자료에서 cost 구간이 가장 큰 관측 단계이며 장애물 수 증가에 따라 분포가 커진다. GroupPlanner::plan이 포함된 prepare p95는0.005~0.269ms다. **관측된 cost 구간을 후속 세분화 대상으로 정할 수 있지만 특정 모듈을 근본 원인으로 확정할 수 없다.** cost에는 투영/장애물 비용/그룹 평가 등이 함께 있고 wall-clock에는 호스트 스케줄링 영향도 섞인다.

raw/tracked 전처리, 로그 쓰기, prediction/group의 독립 span과 OFF 비교가 없으므로 각 overhead의 인과 기여는 미확정이다. row 구성 p95가 작다는 사실만으로 전체 로그 I/O 비용이 작다고 결론내리지 않는다. DDS subscriber 수신 지연은 미측정이다.

## 6. 실패 보존 및 재현

최초 장애물3개/60초 시험은 발행1,896회로 2,000회 요구에 실패했다. 관측 Hz31.608, p99 46.436ms, 초과1862/1896이었다. 기대값을 낮추지 않고 정상 입력 구간을90초로 늘린 후속 시험과 구분했다. 실패 CSV/로그는 `/tmp/adp-load-3.csv`, `/tmp/adp-load-3.log`, `/tmp/adp-load-3-failed-summary.json`에 있다.

최종 원시 CSV는 기존 `adp-cpp2-dev`의 `/tmp/adp-load-final-{0,1,3,5}.csv`, 로그는 같은 접두사의 `.log`, 상세 주행은 `.csv.detail.csv`다. 컨테이너 삭제 시 사라질 수 있다. Git에는 작은 JSON/분석 코드만 올린다. 원시 CSV 4개 SHA-256:

- `0`: `cf7f0e448623944ca7f0d5d32df4320111e4ca46e08e38bc7b3ab29d53a6c047`
- `1`: `2b1ee799834f590c9da9f273593dc0d0c4dd4d6d4a9fc15eb0bcfccd070129e1`
- `3`: `a2fcf765ed1d8ac563319622724f06e48f6f3ec8e7158cf9e92851a904cfbdb9`
- `5`: `ff6a53b36c8314654588c8073a179eb3ecb07a33854b31be3dc38e510d70cfeb`

기존 컨테이너와 bind mount(`/work`)에서 재계산하는 명령이다. CSV 경로가 달라지면 분석기의 기존 증거 키 매칭 경로도 맞춰야 한다.

```bash
docker exec adp-cpp2-dev python3 -B /work/b-followup-20261202/reanalyze.py   /tmp /work/b-followup-20261202/performance_reanalysis.json
```

이번 실행에서 지문·기존 요약 일치 검사를 통과했다. CSV 연속 ID 검사는 있지만 독립 종료 카운터가 없어 A v1 finalized 무결성을 인증하지 않는다. 기존 자료는 관측 행 기반 증거로 유지한다.

## 7. 다음 공동 벤치마크 제안

고정 A/B와 동일 K/T·장애물·seed·입력 시각을 유지한다. CPU 부하를 맞추고 OFF/timing-only/full Profile을 AB/BA 순서로 반복한다. 첫100발행 warmup 뒤 같은 표본 수를 확보하고 시도/발행/미발행, 시작·반환 지연, 실제 Hz/25ms 초과율, 계산 단계, 손실·RSS를 함께 기록한다. timing-only는 현재 Profile 동시 활성화에서 분리해야 하므로 공동 계약 뒤 최소 수정한다.

A의 p95 +0.5ms 또는 약5% overhead는 승인 전 제안값이다. samples/horizon/장애물 수를 줄여 기존 성능 미달을 숨기지 않는다. A가 정리한 팀장 사본 Berlin 성적과 B의 고정 원형 합성 부하는 다른 시험이므로 성능 우열이나 완주율로 직접 비교하지 않는다.

[기존 전체 요약](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/test/acceptance_results.json) · [이번 단계별 재계산](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/performance_reanalysis.json) · [재계산 코드](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/reanalyze.py) · [A Profile 실제 경계](https://github.com/juwjang/ADP/blob/80ad37c9aa0b9e618c76e59eeefcb6db3750082c/c%2B%2B1/cpp/src/mppi_step.cpp)
