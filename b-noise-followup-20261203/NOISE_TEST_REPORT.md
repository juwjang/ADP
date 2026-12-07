# B 센서 노이즈 시험 결과·차단 현황

2026-12-04 · **부분 완료 / 본시험0/25 · 12/5 이전 진행 장애 보고용**

A-05 B 회신은 `8441a24`로 push했다. B-1/B-3~B-6 승인 제안, B-2 입력 키 세부 제안이며 공동 확정 전 운영 계측 구현은 시작하지 않았다. 팀장 시험용 코드는 `251497251b65fee4d574e0648843b61eba2877a6`로 고정했다. 공식 B 운영 소스·A 수치 엔진·Gym/race_manager·gap_close 값은 변경하지 않았다.

## 실제 수행 결과

| 실행 | 실제 결과 | 처리 |
|---|---|---|
| smoke-base: relay 없는 무장애물3랩 | Berlin PNG 누락으로 Gym 기동 실패, drive0 | 준비 실패 보존. 일치 지문 자산 복원 |
| smoke-base-r1: 동일 조건 재시도 | PF 초기화 첫 시도 성공. 완주0랩, 첫 진행 lap0 벽 충돌1회, 장애물 충돌0 | 기준 실패. 본시험으로 넘어가지 않음 |
| relay 단위·분석 시험 | 12/12 PASS | zero/bias/seed/분포/disabled/invalid, 보간·yaw wrap·결측·집계 오류 방어 |
| 실제 ROS relay | zero/bias/Gaussian 각200개, 총600개 수신·발행, 직렬화 결과 일치 | yaw rate 외 필드·stamp·frame·covariance 보존 |
| 실제 ROS 설정 오류 | 음수sigma, 음수noise seed, input/output 동일 topic3건 거부 | self-loop 방지 |
| 정지 relay→EKF 감사1 | recorder의 미지원 2인자 callback 오류 | 실패 기록 보존, 수정 후 새 폴더 재검증 |
| 정지 relay→EKF 감사2 | 4,089/4,089 수신·발행, EKF imu0=/b_noise/imu, drive publisher0 | PASS; 주행 결과 아님 |
| 본시험 A~E | 모두0/5, 합계0/25 | baseline_gate_failed, 전체 ID 보존 |

첫 smoke 실패를 제외하거나 재시도로 덮어쓰지 않았다. 정지 감사와600개 메시지 시험을 주행 판수로 세지 않는다. 별도 A의25판 또는 PF 담당자36판은 B 수행 결과에 합산하지 않는다.

## 무노이즈 주행 실패

smoke-base-r1은 초기 PF 오차 약.015m/.00105rad로 초기화 관문을 통과했다. scorer 기준 timing 시작 후7.297초, lap0에서 벽 충돌(-2.244,-4.649)이 기록됐다. race 시작 시각과 첫 drive 시각 및 scorer timing 시작은 다르다. run.json의14.013초는 하니스 주행 구간이며 랩타임이 아니다. 팀장 기준3랩·약11.5초/랩·무충돌을 재현하지 못했다.

요청·실제 배치 장애물은0개(race.log), 제어기 n_obs는0~2였다. 벽/인식 오차의 영향 후보지만 실제 상자 오인 원인까지 확정하지 않았다. 단일 drive publisher이며 GT 직접 소비는 감사한 제어 경로에서 관찰되지 않았다.

| 지표 | 충돌 전 구간 / 유효 표본 |
|---|---:|
| PF 위치 RMSE / p95 | .346994m / .510247m, n155 |
| PF yaw RMSE / p95 | .088728rad / .182064rad, n155 |
| 속도 모델 RMSE / p95 | .232236m/s / .533329m/s, n517 |
| EKF 속도 RMSE / p95 | .318388m/s / .687100m/s, n513 |

첫 양의 drive부터 scorer의 ROS 로그 충돌 시각까지 GT header를 보간했다. 양쪽 GT 표본이 각각50ms 이내인 경우만 사용하고 yaw는 원형 차분한다. 같은 map 발행 기준점, lag 보정 없음. 충돌 뒤 표본을 포함한 전체 발행 구간 오차도 smoke_summary.json에 별도 보존했다(PF 위치 RMSE .942m). 충돌 뒤 정지·추정 변화가 전체 오차를 키우므로 사전 구간과 섞지 않는다.

전체 관측 drive475개, 수신 기준37.00Hz, 간격p95 38.64ms. trace476행의 callback_ms 중앙값19.11ms, p95 37.58ms, 최대60.80ms다. subscriber 수신과 publisher trace 행 수의 차이를 숨기지 않는다. 초기화·정지 포함 여부와 계측 경계가 다르므로 A-05 정식 성능 결과나 과거 B의 합성 부하와 직접 비교하지 않는다. 호스트 CPU가 전용으로 격리된 실시간 벤치는 아니다.

![무노이즈 smoke 진단](smoke_diagnostic.png)

PF 오차 증가·TF 시각 초과에 따른 scan 폐기·계산 지연이 관찰됐다. 하지만 한 판만으로 충돌의 근본 원인을 PF, TF, 속도 모델, MPPI 중 하나로 확정할 수 없다. 원래 이미지 PF는3000/rm이고 팀장 성공 환경의 동일 PF/입력주기 증거는 미확보다. 12/4 새 PF 측정 브랜치20738b5의 기본 PF 갱신률·0.7배율 충돌 보고는 별도 참고다. 임의로 PF lite·속도하향·제어 튜닝을 적용하지 않았다.

## relay 구현·검증

sensor_msgs/Imu.angular_velocity.z에 독립 seed의 평균0 Gaussian과 일정 bias를 더한다. 원본은 deepcopy하며 timestamp/frame/다른 물리량/covariance를 보존한다. sigma0/bias0 또는 disabled는 값 그대로다. 입력BEST_EFFORT/volatile/depth50, 출력RELIABLE/volatile/depth50로 현재 센서와 EKF의 QoS와 호환된다. 파라미터는 실행 중 고정하며 잘못된 값과 해석된 동일 토픽을 거부한다. source topic을 덮어쓰지 않는다.

100,000개 분포 표본의 실제 평균/표준편차는 noise_statistics.json에 있다. 실제 ROS600개는 같은 seed 입력 순서의 예상 메시지와 직렬화 바이트로 대조했다. 정지 EKF 연결에서 relay 자체 callback 진입→publish 정상 반환 지연은 p50 .279ms, p95 .516ms, p99 .638ms, max1.386ms였다. DDS 수신까지의 end-to-end 추가 지연이나 주행 중 부하를 의미하지 않는다. 원본 IMU/relay/EKF graph와 imu0 마스크도 확인했다.

## 조건별 성능과 미실행

| A 무노이즈 | B sigma.01 | C sigma.05 | D sigma.10 | E bias+.02 |
|---:|---:|---:|---:|---:|
| 0/5 | 0/5 | 0/5 | 0/5 | 0/5 |

모든 조건의 완주율·충돌률·paired 효과·noise 악화 임계값은 **미산출**이다. 0판은0% 성공이 아니라 미실행이다. 단일 무장애물 실패를 장애물3개 A군의 결과로 편입하지 않는다. zero relay 주행 baseline과 gap_close0 비교도 미실행이다.

trial_manifest.json의25개 ID와 순서는 고정했고 gate.json의 baseline=false를 유지한다. runner가 이를 거부하는 시험도 통과했다. 남은 ID/명령은 NOISE_TEST_PLAN.md에 있다. 새로 발견한 seed2029 원본은 없으며 이번에 원인 추측/replay를 수행하지 않았다.

## 12/5 이전 팀장에게 전달할 메시지

> B는2514972 시험 묶음과 gap_close=.05를 고정하고 격리 환경을 구성했습니다. 지도 누락은 기존 검증 지문과 일치하는 자산으로 해결했지만, 무노이즈·무장애물3랩 smoke가 첫 랩 벽 충돌로 끝나25판 본시험을 보류했습니다. 실제 PF3000/rm, TF age 초과 경고, 충돌 전 PF 위치RMSE .347m·EKF 속도RMSE .318m/s가 관찰됩니다. 원인 확정이나 파라미터 최적화는 하지 않았습니다. 성공한3랩 환경의 PF 소스/localize.yaml, scan·EKF 주기, TF/republisher 설정, 이미지·바이너리 지문 및 원본 baseline 로그를 공유 부탁드립니다. relay 독립/ROS/EKF 연결 시험은 완료했고25개 manifest도 고정했습니다. 환경 차이를 해결한 뒤 기준 smoke부터 재개하겠습니다. 현재 상태로12/8 완료를 확약할 수 없습니다.

## A 담당자에게 전달할 메시지

> A-05 B-1~B-6 회신안을 push했습니다. 역할·키·reset·예외·writer·모드를 제안했으며 공동 확정 전 구현은 하지 않았습니다. 별도 노이즈 시험은 같은2514972지만 B 환경의 baseline이 실패해 본시험0/25입니다. A의f62726c 결과와 혼합하지 않습니다. 성공 baseline의 PF/TF/EKF 환경 지문과 설정을 공유해 주시면 차이를 먼저 확인하겠습니다.

외부 메시지는 자동 발송하지 않았다. 공식 최종 Berlin 평가·운영 승인·공통 계측 확정과 이번 개발용 작업은 별개다. 완료된 독립 도구와 증거를 전달하며 남은 주행은 명시된 gate와 외부 환경 확인 후 재개한다.

## 기준 실패 심층 조사 갱신 (2026-12-05)

[BASELINE_FAILURE_ANALYSIS.md](BASELINE_FAILURE_ANALYSIS.md)에 A/PF 공개 자료 비교와 원시 bag·trace 분석을 추가했다. 충돌 전 PF/scan은14.95/78.40Hz, TF 폐기 경고는 최소10회였다. n_obs=1은 출발9.257초 뒤 처음 나타났으며 2개 관측은 충돌 전 구간에 없었다. 주요 소스/설치본4쌍은 일치하고 새 설치 오류는 확인되지 않았다. 환경 수정·추가 주행 없이 baseline=false 유지. A의25판과 중복 필요성에 대한 팀장 합의도 별도 게이트로 고정했다.


## 후속 로컬 기준 주행 복구 (2026-12-06)

[복구 결과 및 재현 자료](baseline-repair/README.md): PF1000/rm·전용 컨테이너 완전 재기동으로 seed1/1/2/3의4판 연속3랩 무충돌 및 별도 새 컨테이너 재현을 확인했다. zero relay는1/2판 성공이며 시계 역행·일시 정지·느린 랩은 잔여다. 과거 실패 기록과 공식 gate는 유지하며 공식 노이즈 시험 재개 승인을 의미하지 않는다.


## Zero relay 후속 검증 (2026-12-07)

[신규 실제 검증 결과](ZERO_RELAY_VALIDATION.md): 7회 시도·6회 출발, no-relay3/3 완주, zero-relay2/3 완주로 3연속 기준 미통과. 준비 실패1회와 벽충돌1회를 보존했다. 공개 wrapper를 실제 주행에 사용했고, 시간 역행→ROS timer 공백→pose-stale 정지를 별도 진단으로 확인했다. 근본 충돌 원인·호스트 시간 공급 주체는 미확정이며 노이즈 본시험0회, 기존 gate 유지.
