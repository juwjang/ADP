# B 센서 노이즈 시험 계획 및 재개 지점

2026-12-04 · 본시험 전 고정 · **현재 무노이즈 기준 실패로 실행 보류**

## 기준

시험 코드 `251497251b65fee4d574e0648843b61eba2877a6`의 noise_test_1203/GUIDE.md와 run.sh를 사용한다. 공식 B `0704eff`의 194개 시험이나 A 공식 수치 `80ad37c`와 구별한다. 시험 묶음을 공식 c++1/c++2에 덮어쓰거나 merge하지 않는다. A의 별도 25판 결과(f62726c)와 PF 담당자의 측정(20738b5)은 참고자료이며 B의 새 결과에 합산하지 않는다.

Berlin / pose_source=pf / 배율0.7 / 설정C / gap_close=.05 / bounds_margin=.08 / K1024·T30·dt.05 / model_st_substeps2. 실제 바이너리 무입력 ROS parameter 조회값은 mppi_parameters_verified.json에 있다. 기존 smoke 주행 중 전체 dump는 timeout이어서, 이 조회는 동일 바이너리와 저장된 extra_params.yaml을 별도 domain74에서 확인한 증거임을 명시한다.

| 조건 | gaussian_std(rad/s) | constant_bias(rad/s) | 반복 |
|---|---:|---:|---:|
| A | 0 | 0 | 5 |
| B | .01 | 0 | 5 |
| C | .05 | 0 | 5 |
| D | .10 | 0 | 5 |
| E | 0 | +.02 | 5 |

각 조건에서 MPPI seed1~5, 공개 개발용 장애물 seed2030, noise seed1000+MPPI seed를 사용한다. 세 seed 역할을 분리한다. B/C/D는 같은 난수 seed를 대응시키지만 실제 메시지 순서·손실·주행 변화까지 동일하다는 보장은 아니다. 동일 seed와 입력 순서에서만 relay 난수가 재현된다.

모든 A~E가 동일 relay를 통과한다. A는 sigma/bias만0이다. 원래 relay 없는 smoke는 별도 환경 기준이다. covariance·EKF 설정은 고정하고 yaw rate만 바꾼다. 평가 노이즈 규격은 미상이며 위 단계는 개발 실험이다.

## 순서와 판정

25개 ID와 순서는 trial_manifest.json/sha256에 고정했다. seed1의 A→B→C→D→E, seed2의 B→C→D→E→A 등 순환 순서로 조건의 시간대 편향을 줄인다. 한 번에 하나의 시뮬레이션만 실행한다. 각 판 장애물3개 요청, 10랩 목표, 하니스200초 제한(초기화 시간과 구별)이다. 실제 배치와 인식 수는 다를 수 있으며 모두 기록한다.

완주/무충돌 랩/충돌 유형·lap/정체/timeout/setup_error를 전 시도 분모에 보존한다. 자동 재시도는 없다. 확인된 환경 실패만 원인을 수정한 후 새 suffixed ID로 재시험할 수 있고 원래 실패도 남긴다. 성적이 나빠서 seed·단계·gap_close를 바꾸지 않는다. gap_close=0 진단은 본시험과 별도 합의·표시하며 현재 미실행이다.

실행 전 기존 gym_bridge/mppi_racer_cpp/ekf_node 프로세스가 있으면 runner는 거부한다. 전용 컨테이너 내 이번 시험의 process group만 SIGINT→필요시 TERM으로 종료하며 다른 컨테이너/사용자의 프로세스·공유메모리를 삭제하지 않는다. private IPC와 새 프로세스 그래프를 확인한다.

## 게이트

1. 동일 지도 지문과 팀장 시험 SHA·바이너리/파라미터 확보.
2. GT 직접 소비 없는 실제 sensor/TF 경로, 단일 drive publisher 확인.
3. relay 단독 시험 및 noisy topic→EKF 소비 확인.
4. relay 없는 무장애물3랩 smoke가 충돌 없이 팀장 기준(약11.5초/랩)에 합당하게 재현되어야 한다.
5. zero relay baseline 확인 후 A의25판과 중복 시험 필요성을 팀장과 합의한다. 명시적 합의 전 duplicate_matrix_authorized=false이며 본시험을 실행하지 않는다.

현재 1~3은 제한된 감사 범위에서 확인했으나 4가 실패했다. zero relay 주행과 본시험은 미실행이다. main gate는 false이며 python -O에서도 실행을 거부한다.

## 분석

GT는 읽기 전용 기록·채점에만 사용한다. PF/odom 메시지 header 시각으로 GT를 선형 보간하고 양쪽 표본이 각각50ms 이내일 때만 오차를 계산한다. yaw는 원형 차분이다. map 좌표의 발행 기준점을 그대로 쓰고 lag를 사후 최적화하여 오차를 낮추지 않는다. 유효 표본수·결측·시간범위를 함께 제공한다.

조건별 시도/출발/완주/무충돌 랩/충돌/정체/timeout, 위치·yaw·속도 RMSE/p95, 완주판 랩타임과 발행률·callback 시간을 집계한다. 같은 MPPI seed의 A와 대응 비교하고 전 시도 안정성 지표에서 실패를 제외하지 않는다. n=5 소표본·하나의 장애물 seed 한계를 명시한다. 현재 본시험 데이터가 없어 조건별 우열·한계치는 산출하지 않는다.

## 재개

먼저 팀장/A에게 성공한 smoke 환경의 PF/scan/EKF/TF 설정·버전·이미지와 지문을 받아 차이를 확인한다. 운영 PF/EKF/제어기 튜닝은 별도 합의다. 설정 변경 없이 복구 가능한 환경 원인이 확인되면 새 smoke 폴더에서 재현한다.

```bash
# 전용 컨테이너, 실제 환경 원인 해결 후 새 ID로만 실행
bash /tools/run_in_env.sh --out /evidence/smoke-base-r2 --laps 3 --obstacles 0
# 첫 smoke 통과 후 zero relay 비교
bash /tools/run_in_env.sh --out /evidence/smoke-zero-relay --laps 3 --obstacles 0 --relay --sigma 0.0 --bias 0.0
# 기준/zero relay 통과 및 팀장의 중복 시험 합의 확인 후에만
python3 /tools/run_matrix.py --evidence-root /evidence/matrix
```

남은 ID는 **A01~A05, B01~B05, C01~C05, D01~D05, E01~E05 모두25개**다. 정확한 순서·noise seed는 manifest를 따른다. 진행 가능 여부는 12/5 이전에 팀장에게 현재 baseline 차단을 전달하고, 환경 자료 수령 후12/8 목표 가능성을 다시 판단해야 한다.
