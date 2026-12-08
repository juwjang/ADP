# B zero relay 최종 후속 검증 — 2026-12-07

GitHub 원본: [보고서](https://github.com/juwjang/ADP/blob/주성호/b-noise-followup-20261203/ZERO_RELAY_VALIDATION.md)

## 판정

**zero relay 개발용 기준 미통과. 안정화 완료가 아니다.** 신규 7회 시도 중 6회 출발: 3랩 무충돌 5회, 첫 랩 벽 충돌 1회, 출발 전 준비 실패 1회다. no-relay는 3/3 출발·완주(총 시도4), zero-relay는 3/3 출발·2/3 완주다. zero 순서는 seed1 성공 → seed2 실패 → seed3 성공이며 3연속 성공을 달성하지 못했다. 과거 zero 1/2 결과와 합산해 새 성공률을 만들지 않는다.

노이즈 본시험은 **0회, 미실행**이다. 실제 팀장 승인 근거가 제공되지 않았고 기존 `gate.json`의 false 값을 그대로 보존했다. 추가로 zero 기준도 실패했다. 0회는 0% 성공을 뜻하지 않는다. 노이즈 내성 임계값, 장애물3개 대응, 공식 PF 채택 및 최종 Berlin 안전성을 판정하지 않는다.

## 실제 신규 시험

실행 전 [manifest](zero-relay-20261207/manifest.json)에 6판 순서를 고정했다. seed2 direct 준비 실패만 [별도 변경기록](zero-relay-20261207/amendment-1.json)을 남기고 새 ID로 한 번 재시도했다. 결과가 나쁜 seed를 교체하지 않았다. 완료된 기존 30판은 재실행하지 않았다.

|ID|MPPI seed|입력|결과|완료 랩|충돌|랩타임(s)|
|---|---:|---|---|---:|---|---|
|zr1207-s1-direct|1|direct|laps_done|3|0|12.387 / 11.561 / 11.687|
|zr1207-s1-zero|1|zero|laps_done|3|0|11.638 / 12.379 / 11.568|
|zr1207-s2-direct|2|direct|setup_error|0|미출발|—|
|zr1207-s2-direct-r1|2|direct|laps_done|3|0|11.880 / 11.649 / 12.434|
|zr1207-s2-zero|2|zero|collision|0|1|—|
|zr1207-s3-direct|3|direct|laps_done|3|0|12.358 / 11.628 / 12.436|
|zr1207-s3-zero|3|zero|laps_done|3|0|11.622 / 12.327 / 11.738|

모든 신규 주행은 **공개 `baseline-repair/reproduce.sh`를 실제 사용**했다. 원래 보고서의 공개 wrapper 미주행 상태를 이번 결과와 구분한다. 매 판 새 전용 컨테이너 `adp-baseline-repair-public-zr1207` 전체 재기동, 원본 runtime 복원 및 보호파일 지문 확인을 수행했다. 공식 B 개발 컨테이너와 기존 원시 자료는 보존했다.

Berlin / pose_source=pf / PF1000·rm·angle_step9·variant2 / 분산(.02,.01,.10) / EKF50Hz / 원래 speed_estimator / 배율.7 / 설정C / gap_close.05 / bounds_margin.08 / K1024·T30 / 장애물0 / native clock / OPENBLAS_NUM_THREADS=1을 유지했다. 초기화는 기존 위치.1m/yaw.05rad를 2초 유지하는 절차다. PF RNG는 양쪽 모두 원본 그대로 **고정·기록하지 않았다**. 따라서 같은 MPPI seed를 사용한 비교이며 PF 난수까지 짝지은 비교가 아니다. noise seed1001은 PF/MPPI seed와 별개이며 sigma=bias=0이다.

실제 주행 parameter, graph, summary의 파일 지문과 scorer JSON을 대조했다. 6판 모두 단일 `/drive` publisher, 감사 범위 내 주행 중 GT-free, 지정 설정을 확인했다. zero3판 모두 `imu0=/b_noise/imu`, relay→EKF graph 연결, IMU와 EKF 출력 수신을 확인했다. EKF 내부 메시지별 소비 카운터는 없으므로 매 IMU가 정확히 한 번 사용됐다는 보장은 하지 않는다. GT는 출발 전 수렴 확인과 오프라인 계측에만 사용했다.

## 기존 실패와 성공 직접 비교

지정된 p7 zero 실패, direct 성공, zero-repeat 성공만 [prior_audit.json](zero-relay-20261207/prior_audit.json)과 [prior_errors.json](zero-relay-20261207/prior_errors.json)으로 재분석했다.

- 동일 실행기는 recorder와 relay를 먼저 생성한 뒤 base/EKF를 띄웠다. 세 판 모두 첫 EKF 출력이 최초 IMU보다 앞서며, 이는 모델 odom 입력으로도 EKF가 출력하기 때문으로 해석할 수 있다. zero 실패/성공에서 첫 relay 관측은 첫 관측 drive보다 각각 약28.12/27.72초 앞선다. 프로세스 생성 순서와 실제 최초 메시지 관측은 구분한다. 과거 로그에는 relay callback 최초 진입의 별도 타임스탬프가 없다.
- PF 초기 수렴 최종 위치오차는 실패 .0163m, direct 성공 .0214m, zero 성공 .0122m였다. 과거 실패는 출발 직전에도 약.01m였으나 출발 후 .3초 약.23m, .5초 약.49m로 커졌다(이 두 값은 가까운 receipt 표본 비교, 정식 header 정렬 오차와 별개).
- 과거 실패의 충돌 전 monotonic 보정 PF 위치 RMSE .754m, yaw .223rad, EKF 속도 .595m/s. 최초 관측 drive 이후 약5.647초에 collision event가 기록됐다. 주행 중 stop=0, shield=0, forced_stop=0이었고 IMU/EKF/PF의 100ms 초과 공백 및 주행 중 clock step은 없었다. callback max31.80ms다. 마지막 기록 명령은 속도2.551m/s·조향.385rad였으며 충돌 후 표본일 수 있으므로 충돌 직전 명령이라고 단정하지 않는다.
- 과거 성공 direct/zero의 전체 관측 주행 PF 위치 RMSE는 .129/.140m였다. stop87/41개와 약1.6초 동시 입력 공백이 존재했다. 따라서 stop 존재가 충돌을 충분히 설명하지 않으며, stop 부재도 안정성을 보장하지 않는다.
- 원래 IMU3317쌍 분석은 동일 stamp의 최근 raw를 재사용했다. 이번에는 **양쪽에서 유일한 header stamp + receipt 간격100ms 이내**만 짝지었다. 과거 실패의 raw 중복 header121개를 구분해 확실한3075쌍을 확보했고 yaw-rate 차이 최대0, recorder receipt 차 p95 1.507ms / p99 2.409ms / max39.590ms였다. 121개 모호한 key와 미대응 raw243/relay253행을 버리지 않고 수치로 남겼다. 미대응 수는 recorder 손실·중복 제외·시작/종료 범위를 포함하며 relay 메시지 손실 수가 아니다.
- relay received=published3346, callback p95 .566ms라는 기존 수치는 유지된다. recorder 차이는 DDS와 기록기 스케줄링을 포함하며 순수 relay 지연이 아니다. 성공 zero에서도 확실한5018쌍의 값 차이는0이다.
- 과거 실패는 짧게 끝나 Perception 주기 카운터가 남지 않았다. 실제 age 폐기0으로 대체하지 않고 미계측으로 표시한다. 두 성공 판은 age_drop=0이었다.

## 신규 실패 및 수정 범위

`zr1207-s2-direct`는 `ros2 lifecycle get /map_server` 6초 timeout으로 출발하지 못했다. 초기화·drive·채점 결과가 없는 준비 실패다. map 서비스 응답 timeout 로그가 있으며 지문/디스크 부족은 발견되지 않았다. 전체 재기동 후 새 ID의 1회 재시도는 성공했지만, 그 사실만으로 DDS timeout 근본 원인이 해결됐다고 주장하지 않는다.

공개 wrapper가 준비 실패 후 존재하지 않는 parameters.json을 읽어 FileNotFoundError로 원래 실패를 가리는 문제를 수정했다. 이제 setup_error/setup_failed/init_failed는 원시 증거 위치와 `parameters_verified=false`를 출력하고 exit2로 종료한다. 실제 주행 설정이나 평가를 바꾸지 않았고, 누락 snapshot 회귀시험을 통과했다.

신규 zero seed2 충돌은 관측 drive 이후 약2.337초, 완료0랩·벽충돌1이다. 관측 구간의 충돌 전 보정 PF 위치 RMSE .707m/yaw .341rad, EKF 속도 .543m/s다. 단, recorder가 trace 첫 drive 이후 **약.666초를 놓쳐** 이 오차 창은 실제 출발 직후 일부를 포함하지 않는다. trace는 남아 있으며 전체 행수/대응 행수를 JSON에 기록했다. 초기 drive 발견 지연을 실제 제어 수신 지연으로 단정하지 않는다.

주행 중 clock step과 stop은 없었다. 가중치 정규화 경고는 존재하지만 첫 명시적 uniform-reset 경고와 354.60ms callback/약345ms 입력 공백은 충돌 뒤였다. 이들을 선행 원인으로 사용하지 않는다. underflow 개선, PF 분산/feedback, clock shim 등 이전 실패 시도를 다시 적용하지 않았다.

**실제 해결된 것은 실패 보고 오류와 중복 timestamp 분석 모호성이다. zero-relay 충돌 근본 원인은 미확정이며 주행 안정화 수정은 채택하지 못했다.** 초기 PF 수렴만으로 가속 구간 추정 안정성을 보장하지 못한다는 반복 증거가 있다. 값 변조·stale stop·주행 중 시계 역행을 이 두 zero 충돌의 원인으로 확정할 근거는 없다. 3판 후 추가 성공을 모을 때까지 반복하지 않고, 다음 실험의 근거를 PF 가속 초기 추정·메시지 전달 순서 계측으로 좁혔다.

## 신규 계측 결과

전체 관측 주행창의 monotonic 보정 값이다. 충돌 판은 충돌 후 표본도 포함되므로 바로 위 충돌 전 값과 구별한다. `header - (ROS receipt - monotonic receipt)`로 변환하고 lag가 [-20,200]ms 밖인 모호한 표본을 제외한다. GT 양쪽 보간 bracket≤50ms, yaw 원형 차분을 적용했다. 온라인 timestamp나 stale 제한은 변경하지 않았다. header-only 원래 결과는 new_audit.json의 result.errors에 보존했다. 제외 수·분모·비율은 new_errors.json의 excluded에 있다. n 값은 각 오차 통계에 있다.

|ID|PF 위치m / yaw rad RMSE|EKF 속도 RMSE m/s|PF 수신 Hz|drive 수신 Hz|callback p95 / max ms|실제 TF age 폐기|TF→recorder p95 ms|
|---|---|---:|---:|---:|---|---|---:|
|zr1207-s1-direct|0.138 / 0.034|0.202|48.42|39.10|15.29 / 28.48|0|49.64|
|zr1207-s1-zero|0.130 / 0.033|0.225|48.79|38.89|15.09 / 24.76|0|42.06|
|zr1207-s2-direct-r1|0.163 / 0.071|0.226|46.41|38.85|18.41 / 330.98|1|45.25|
|zr1207-s2-zero|2.230 / 0.565|2.176|43.55|35.59|30.62 / 354.60|미계측|49.05|
|zr1207-s3-direct|0.137 / 0.034|0.220|47.11|39.09|16.23 / 27.85|0|48.78|
|zr1207-s3-zero|0.136 / 0.034|0.226|47.80|39.11|16.42 / 23.08|0|50.34|

TF age는 map→laser stamp부터 recorder ROS receipt까지의 전체 노드 수명 값이며 Perception lookup 순간의 age가 아니다. 제외 수와 실제 Perception 카운터를 별도로 기록했다. 발행률 대신 recorder 수신률을 표기했다. 기록기는 BEST_EFFORT이므로 누락을 발행자 손실로 환산하지 않는다. seed2 실패의 주행 구간에 clock step이 없으므로 큰 오차를 시각 중복 집계만으로 설명할 수 없다.

## 시간 문제, 남은 일, 재개

[시간 역행·정지 분석](TIME_RESET_ANALYSIS.md)에 동일 실행 내 역행, default/steady timer 분리 진단, pose stale 분기와 한계를 정리했다. 시간 문제는 미수정이다. 일반적인 안정성 검증이 완료됐다는 의미가 아니다.

1. PF 담당자와 첫 가속 약0~1초 PF/odom/IMU 및 중요도 가중치 유효성의 읽기 전용 계측 범위를 합의한다. 기존 실패한 알고리즘 교체를 자동 재적용하지 않는다. PF 난수 통제를 새로 도입한다면 양쪽에 동일 정책을 적용하고 전 시험 순서를 새 manifest에 고정한다.
2. 호스트 담당자가 WSL time-sync와 NTP/Hyper-V 경합 가능성을 확인한다. 이번에는 시스템 시간·Windows/WSL 설정·동기화 서비스를 변경하지 않았다. Gym 및 제어 정책의 변경도 하지 않았다.
3. 원인별 최소 조치 후 새 ID·새 manifest로 zero seed1/2/3을 검증한다. 현재 실패는 남긴다. 기준 통과와 팀장의 중복 노이즈 범위·중단 기준 승인이 모두 있어야 장애물3개 본시험을 시작한다.

재개 명령 예시(새 실험 목적/순서를 먼저 고정, 아래 명령은 미실행):

```bash
cd /home/user/projects/ADP
export REPAIR_BUNDLE=/home/user/adp-local-baseline-repair
export KIT_DIR=/home/user/projects/ADP/.refs/noise-2514972
export OUTPUT_ROOT=/home/user/adp-zero-relay-20261207
export REPAIR_CONTAINER=adp-baseline-repair-public-zr1207
bash b-noise-followup-20261203/baseline-repair/reproduce.sh zr-next-hypothesis-s1 --seed 1 --relay --check-only
bash b-noise-followup-20261203/baseline-repair/reproduce.sh zr-next-hypothesis-s1 --seed 1 --relay
```

12/8 목표 기준 실제 수행·분석·재현 도구·보고서는 확보했으나 zero 안정화와 노이즈 본시험 완료는 미달이다. 신규 원시 증거는 `/home/user/adp-zero-relay-20261207/`에 보존한다. 기존 `/home/user/adp-local-baseline-repair/`는 원본 그대로이며 raw bag/CSV·수업 소스·바이너리를 업로드하지 않는다.

## 공유 메시지

- 팀장: “B 신규7회 시도(출발6) 결과 direct3/3 완주, zero2/3 완주·seed2 벽충돌로3연속 기준 미통과입니다. 시각 역행→ROS timer 공백→pose-stale 정지 경로는 별도 진단으로 좁혔지만 충돌 원인은 분리 조사 중입니다. 본시험0회, gate 유지입니다. 시간환경 조치 범위 및 기준 통과 후 중복 노이즈 시험 목적·중단 기준 합의가 필요합니다.”
- PF 담당자: “zero 실패 두 판은 초기 수렴 후 가속 중 PF 오차가 커졌고 주행 중 clock step/stop은 없었습니다. 최신 실패의 첫 uniform-reset 경고와 긴 callback은 충돌 뒤라 원인으로 확정하지 않았습니다. 최초1초 계측과 PF 난수 통제 정책을 함께 검토 부탁드립니다.”
- A 담당자: “복구 환경 신규 direct3/3, zero2/3 완주이며 A25판과 합산하지 않았습니다. PF1000/rm·완전 restart 환경 결과이고 장애물3개 본시험은0회입니다. 노이즈 내성 비교는 아직 불가합니다.”

외부 메시지는 발송하지 않았다. 상세 집계/지문: [results.json](zero-relay-20261207/results.json), [new_audit.json](zero-relay-20261207/new_audit.json), [new_errors.json](zero-relay-20261207/new_errors.json).

## 2026-12-08 최종 후속

시간 중지·원복 비교와 복구 지연 사실은 [시간 진단](final-followup-20261208/TIME_SYNC_DIAGNOSIS.md), 첫 drive 기록 개선 및 PF 원인 분리는 [PF 초기 가속 분석](final-followup-20261208/PF_INITIAL_ACCELERATION.md), 추가 실행 전체와 gate/A-05 상태는 [최종 현황](final-followup-20261208/FINAL_NOISE_STATUS.md)에 기록했다. 이 문서의 과거 결과는 유지한다.
