# PF 초기 가속 원인 분리 — 2026-12-08

## 판정과 실제 변경

첫 drive 기록 누락은 신규 최초 4판 모두 해소했다. PF 충돌의 단일 원인은 확정하지 못했으며 운영 PF/EKF 알고리즘 수정은 채택하지 않았다. 시험 사본에서만 기록 준비 확인, 읽기 전용 내부 계측, 선택적 NumPy PF seed 제어를 추가했다.

recorder executor의 실제 callback 실행과 파일 준비를 확인한 뒤 기존 harness를 시작한다. 최초 drive는 controller trace와 speed_estimator의 실제 소비 명령, recorder header를 대조했다. 최초 4판의 ready 여유는 29.28~32.70초였다. DDS discovery가 항상 보장된다는 주장이 아니라 이번 실행에서 실제 최초 명령 일치를 확인한 것이다.

## 최초 원인 분리 4판 — MPPI seed2

| PF seed | 경로 | 결과 | 초기 3초 PF 위치 RMSE m | yaw RMSE rad | EKF vx RMSE m/s | 모델 vx RMSE m/s | 초기 update / reset |
|---|---|---|---:|---:|---:|---:|---:|
| 미고정 | direct | 3랩 무충돌 | .1262 | .0221 | .3636 | .1839 | 150 / 0 |
| 미고정 | zero | 첫 랩 벽 충돌 | .1633 | .0262 | .3663 | .2094 | 150 / 0 |
| 101 | direct | 2랩 후 벽 충돌 | .1699 | .0346 | .3855 | .2453 | 97 / 0 |
| 101 | zero | 3랩 무충돌 | .4005 | .1421 | 1.0539 | 1.2583 | 103 / 5 |

실행 ID와 모든 실패는 [results.json](results.json), 사전 순서는 [isolation_manifest.json](isolation_manifest.json)에 보존했다. 이전 7회 시도/6회 출발의 direct 3/3, zero 2/3 및 준비 실패 1회도 [이전 검증](../ZERO_RELAY_VALIDATION.md)에 그대로 남아 있다.

## 선후 관계

미고정 zero 실패는 첫 drive 후 위치 오차 >.5m가 13.725초, yaw 오차 >.2rad가 13.994초, raw weight 합 0이 14.162초, uniform reset이 14.165초, 충돌이 14.959초였다. 위치·방향 오차 확대가 가중치 소실보다 앞섰다. raw weight 1000개는 모두 0이고 비유한 값은 0이었다. 주행 중 clock step과 stop은 없었다. 12.600초 PF 수신 공백 106.6ms는 있었지만 IMU/EKF/control pose/drive의 100ms 초과 공백은 없었다. 이것만으로 해당 PF 공백을 최초 원인으로 확정할 수 없다.

고정101 direct 실패는 yaw >.2rad가 17.792초, 첫 reset 20.191초, 위치 >.5m 20.252초, clock step 21.571초, 충돌 32.319초였다. 방향 오차는 시각 역행보다 먼저 발생했다.

고정101 zero 완주에서는 1.835초 시계 역행 이후 2.552초 위치 >.5m, 2.820초 reset, 2.937초 yaw >.2rad가 관측됐다. 시간 공백이 초기 추정을 악화할 가능성을 보여 주지만 이 판은 완주했다. 초기 오차나 reset 하나만으로 충돌 여부를 설명할 수 없다.

## 가설별 결론

| 가설 | 확인된 근거 | 남은 한계 |
|---|---|---|
| relay 순서/지연 | 실제 relay→EKF 연결과 PF가 소비한 EKF odom/scan sequence·시각 계측 | EKF 내부 원본 IMU callback 소비 순서까지 계측하지 않아 인과관계 미확정 |
| 초기 속도 과도응답 | EKF·모델 vx 오차 및 PF 보정항 기록, 성공/실패 모두 음의 초기 보정 존재 | 보정 제거 등 기존 실패 실험을 반복할 근거 없음 |
| motion update | 실제 action과 odom sequence, 사용 scan을 기록 | 동일 입력 재생이 아니므로 motion 모델 자체 결함으로 분리 불가 |
| 가중치/resampling | 실제 resampling·reset 위치 계측; 실패에서 오차 확대가 zero weight보다 먼저 | 낮은 ESS는 성공/실패 양쪽에 존재; 단일 원인 아님 |
| PF 난수 | 생성자 첫 draw 전 seed101, 초기 RNG hash 두 판 동일 | callback 순서·update 횟수가 달라 완전 paired 입력 아님 |
| 실행 변동 | 초기 평균 update 시간 14.0/14.1/28.3/21.6ms, 횟수도 다름 | 계측의 시간 부담과 CPU/스케줄링 효과 미분리 |

PF seed101의 생성자 전 RNG SHA256은 `2406f8fd26c0c703b5afdd400021c30757d4a1c5237712530f172dc725a6c56e`, 후는 `290e564a02110ed62c91522c3649e4eb812ca99da5bd3171e8e93c5ba5e53c7f`였다. MPPI seed, PF seed, 장애물 seed2030(장애물0), noise seed1001(크기0)을 구분했다. 공식 기본 PF 난수 정책은 바꾸지 않았다.

## 계측 검증·해석 범위

설치 시 원본 SHA와 AST를 확인하고 추가 계측 문장을 제거한 AST가 원본과 같은지 검사했다. 1000 particles/20 updates의 합성 중립성 시험에서 particles, weights, NumPy RNG 상태가 정확히 일치했다. 이는 수학적 경로 중립성 검사이며 실행 시간 무영향을 보증하지 않는다. 버퍼·이벤트 상한을 두었으며 particle 배열을 매 callback 출력하지 않았다. 공식 PF 소스는 공개·수정하지 않았다.

시간은 실제 첫 drive header와 일치하는 모델 callback의 realtime-minus-monotonic offset으로 정렬했다(약 .1ms trace 정밀도). header lag가 -20~200ms 밖인 표본은 제외하고 제외율을 JSON에 남겼다. GT는 기존 출발 전 초기화 검사와 오프라인 오차 평가에만 사용했으며 주행 중 제어기·PF·EKF·속도모델의 GT 구독 부재를 graph snapshot으로 확인했다. graph 평가는 첫 drive부터 충돌/마지막 drive까지만 포함하며 종료 후 빈 publisher를 주행 위반으로 계산하지 않는다. snapshot 검사는 메시지별 완전 추적을 대체하지 않는다.

과거 두 bag은 EKF odom, PF RNG와 내부 weight 상태가 없어 정확한 PF 재생 입력으로 사용할 수 없다([replay_assessment.json](replay_assessment.json)). 새 원시 JSONL/CSV는 로컬에 보존하고 공개 결과에는 수치와 SHA256만 포함한다. 다음 담당자는 실패의 첫 큰 yaw/위치 오차 전 실제 odom-action/scan 대응과 EKF 소비 순서를 우선 확인해야 한다. 근거 없이 covariance·분산·log-likelihood·feedback 설정을 재탐색하지 않는다.

## 최종 6판 반영

전체 결과는 [최종 현황](FINAL_NOISE_STATUS.md#최종-실행-결과--2026-12-09-집계-확정)에 추가했다. 최초 유효 drive(speed > .1) 기록은 총 10/10판 확인됐다. 최종 zero 3판 초기 PF 위치 RMSE는 .1572/.1635/.1438m, yaw RMSE는 .0222/.0251/.0194rad였다. 세 판 모두 완주했으나 시간 역행·센서 공백과 일부 stop이 남았다. 최종 direct seed2의 충돌 직전 +216.416초 시각 점프 때문에 해당 전체 오차를 PF 단독 성능 수치로 해석하지 않는다. 단일 원인이나 운영 알고리즘 수정의 유효성은 여전히 미확정이다.
