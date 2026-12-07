# 무노이즈 기준 주행 실패 원인 조사 및 환경 비교

2026-12-05 · B 기준359ededc85a427da350dffa386242b1554a94f5f · **원인 미확정, 기준 재시험 보류, 본시험 자동 재개 금지**

## 판단

B 충돌은 최초 양의 drive 후10.357초, scorer timing 시작 후7.297초에 발생했다. PF 위치 오차·TF 시간 초과·속도 추정 과도응답이 장애물 인식보다 먼저 관찰됐다. 초기화 뒤 동적 추정/시간 정렬 문제라는 관찰을 단일 근본 원인으로 확대할 수는 없다.

주요 소스와 설치본4쌍은 일치한다. 지도 누락은 첫 준비 실패의 확인된 원인이지만 복원 후 충돌 원인이라는 증거는 없다. 새 설치 오류가 확인되지 않아 환경·운영 파라미터 수정과 기준 재시험은 수행하지 않았다. 이번 추가 smoke0판, 본시험0판. 기존 실패와 baseline=false를 보존했다. A의25판과 중복 시험 필요성이 합의될 때까지 본시험은 별도로 차단한다.

## 자료와 시험 조건

12/4 git fetch origin 후 아래 고정 자료를 분석했고12/5 문서를 완료했다. 다른 브랜치 merge/수정 없음.

- [A 전체 결과](https://github.com/juwjang/ADP/tree/f62726c8ad748f14db365e64611ca3733ccd165e/noise-results-20261203): README, runs28행, conditions5행, paired_vs_base75행.
- [PF 측정 자료](https://github.com/juwjang/ADP/tree/20738b530ac112f654d6970c8aac742ba55fbb7b/pf/pf_evaluation): README, tables.md, runs_table.md36판, 실행/분석 소스.
- [팀장 시험 묶음](https://github.com/juwjang/ADP/tree/251497251b65fee4d574e0648843b61eba2877a6/noise_test_1203): 설정C, GUIDE/run.sh, 초기화 하니스와 GT 패치.
- B 기존 보고서·감사·manifest, smoke-base-r1 bag_0.db3/trace.csv/base.log/mppi.log/race.log/init_log.json, monitor/signals.csv/tf.csv/graph.json 및 설치 파일.

A gate01은3랩(11.630/11.721/11.651초), 충돌0이다. 본시험25시도·24출발·2완주·22충돌·1준비 실패, 무노이즈5판도 모두 충돌했다. gate CSV의 requested_obstacles=0과 placements_observed=4는 함께 기록되어 있지만 공개 묶음에 생성기·원본 배치 기록이 없다. 실제 장애물4개라고 재해석하지 않고 원본 확인 항목으로 남긴다.

PF 측정은 **PP 제어기, race_manager OFF, 다른 초기 위치**다. default .7은13.7Hz·6.7초 벽 충돌, lite .7도31.9Hz·4.7초 충돌이다. 최신 GT 비교·0.3m/s 이상 표본의 평균 오차를 계산했다. B는 MPPI/race_manager와 header 보간 RMSE를 사용한다. PF의 CPU 원인 해석 및 lite 권고를 B의 인과 검증 결과로 사용하지 않는다.

## 성공/실패 환경 비교

| 항목 | B 확인값 | A/팀장 성공 환경 및 PF 자료 |
|---|---|---|
| 이미지/설치 | misys:forza_full, 이미지e59f36ce…; 전체 지문은 evidence_manifest.json | A 성공 이미지 ID·설치 지문 미공개. PF는 WSL2/Docker·12스레드·GPU 없는 노트북/RViz |
| PF 소스/localize | 소스3cb9be6d… / yaml015f65a6…; 각각 설치본과 동일 | A gate01 원본 미공개. PF/README는 수업 PF 소스를 저장소에 포함하지 않는다고 명시 |
| PF 설정 | 3000/rm, angle_step9, rangelib_variant2, dispersion(.02,.01,.10) | PF run_all.sh default3000/rm, lite1000/glt CLI override. 나머지 실제 설정·로컬 소스 변경은 미공개. A 값 미확인 |
| PF 출력 | 충돌 전14.951Hz, 간격p50 64.536/p95 89.576/max151.832ms | A 기준 주기 미공개. PF .7 default13.7/lite31.9Hz |
| EKF | 설정50Hz, 실측49.516Hz; IMU yaw rate만, odom0 모델 vx/vy | A relay→EKF→PF 경로 보고; 전체 yaml·주기 미공개. PF 해당 값 미공개 |
| speed_estimator | 지정 최신 파일aa9be38c…; PF gain3/window.2, time_constant.12, speed_gain.97;49.903Hz | A 명령/PF 보정 모델 보고; 실제 설치 지문·dump 미공개 |
| TF | PF map→laser; scan car_state/laser; age.10/lead.04/offset.27; scan stamp 실패 시 최신 fallback·age 초과 폐기 | A/PF 실제 authority·stamp·age·fallback 원본 미공개 |
| scan/인식 | scan 고유 header78.397Hz, 최대 간격46.444ms; raw 출력21.151Hz | A/PF scan 주기·폐기 카운터 미공개 |
| 지도/waypoint | Berlin png/yaml/global_waypoints/speed_scaling4개 지문이 A step5-prep-20261201/evidence.sha256과 일치 | A 과거 지문이며 gate01 당일 불변 증명은 아님. PF는 Berlin 이름 확인 |
| MPPI | SHA2514972, binary d9e37e77…; K1024/T30/seed1/.7/gap.05/bounds.08/ST2 | A gate01 live K1024/T30/seed1/gap.05/bounds.08 일치; binary 미공개. PF는 PP |
| CPU/호스트 | 당시 CPU/호스트 부하 미보존. RViz 기동은 base.log 확인 | A 미공개. PF105%/53.7%는 ps 프로세스 수명 평균이며 충돌 순간 CPU가 아님 |
| overlay/실행 경로 | humble→race_stack/install→/tmp/noise_ws/install; MPPI=/tmp/noise_ws/install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp; detect=race_stack/install/perception_cpp/lib/perception_cpp/detect | A 실제 cmdline/import 경로 미공개. repo SHA 일치는 설치본 동일성을 뜻하지 않음 |
| 초기화 | 하니스(.465,.303,-.194), 위치.1m/yaw.05rad·hold2s. 첫 시도 최종오차.01492m/.00105rad | A 동일 하니스이나 gate01 init_log 필요. PF=(6.009,-11.030), quaternion z/w=(-.7554,.6553), 수렴.1m/5도·hold1s, 주행 전2초 대기 |

[설치본 비교](baseline_install_comparison.json)는 PF 소스·localize.yaml·speed_estimator·EKF yaml의 소스/설치 SHA와 실제 경로를 보존한다. 현재 설치본 검사이며 과거 import 경로 전부의 소급 증명은 아니다. B 당시 manifest·base.log·종료 cmdline과 함께 판단했다. PF 공개 소스에서 확인되는 default/lite 변경은 두 parameter override이며 알고리즘 변경 여부는 확인 불가다.

## 충돌 직전 시계열

시각0=첫 양의 drive header1796304033.272247, 종료=scorer 로그1796304043.6294065. header·로그 ROS 시각을 정렬하지만 callback 수신 순서와 동일하지 않다. trace t는 소수4자리로 첫 행이 경계보다47μs 앞서 보이는 반올림 오차가 있다. 이 분석에서는 그 한 행이 제외됐고 주요 사건과 결론에는 영향이 없다.

| 출발 후 | 관찰 | 해석 범위 |
|---:|---|---|
| .163s | TF age.102s·scan 폐기 경고 | 인식보다 앞서 시간 정렬 문제 관찰 |
| .185s | EKF 절대 속도오차.5m/s 초과 | 초기 가속 과도응답 포함; 고장 임계값 아님 |
| .811/.945s | PF 위치오차.3/.5m 최초 초과 | 정지 초기화 성공이 동적 성능을 보장하지 않음 |
| 1.859s | PF yaw 오차.1rad 초과 | n_obs=0 |
| 2~3s | PF 최대오차.827m, speed 명령 최대7.224m/s | .7은 배율이며 절대 speed cap이 아님. 명령과 실속도 구별 |
| 2.812s | 첫 callback40ms 초과 | PF 오차보다 나중; 지연 하나로 초기 오차 설명 불가 |
| 6.795s | TF 경고 age.196s | 로그 표본 최대이며 전체 최대 아님 |
| 9.257s | trace n_obs 최초1 | 초기 PF 오차가 이 항목 때문에 생겼다고 볼 수 없음 |
| 9~10s | PF yaw RMSE.170rad, steer+.326~+.418rad | 인식·조향이 함께 관찰되지만 회피 인과 미확정 |
| 10.357s | wall collision, 진행 lap0 | 직전 trace speed2.780m/s·steer-.170rad·n_obs1, shield/stop/forced_stop0 |

충돌 전 n_obs>0은38행, 최대1이다. 기존0~2 보고는 충돌 이후까지 포함한다. 충돌 전 shield/stop/forced_stop은 모든 trace행에서0이므로 정지 래치가 먼저 차량을 멈춘 사례가 아니다. scorer 로그는 물리 접촉보다 늦을 수 있어 경계 직전 EKF 오차 급증을 접촉 전 원인으로 확정하지 않는다.

TF 폐기 경고는 충돌 전10개다. 실제 detect 소스의1000ms throttle 때문에 **최소10회이며 총 폐기 수 복원 불가**다. raw 출력 최대 공백443.509ms는 관찰되지만 timer40Hz·최신 scan 처리·TF 실패가 섞여 있다. scan812개와 PF155개의 차이657개를 폐기 수로 세면 안 된다.

PF 소스 odomCB는 EKF header를 last_stamp에 저장하고 update 후 TF에 사용한다. inferred_pose/odom은 발행 시 now()를 쓴다. PF pose 출력률과 TF age는 다른 지표다. lidarCB는 최신 downsampled ranges를 저장하며 scan stamp를 update와 엄밀히 짝짓지 않는다. 시간 불일치 가능 경로는 확인했지만 A 성공 환경과의 차이는 미입증이다. tf.csv에 receipt/GID가 없어 callback 순간 TF cache·fallback 횟수·개별 authority를 완전히 재현할 수 없다.

![충돌 전 시계열](baseline_timeline.png)

[시계열 요약](baseline_timeline.json)은1초별 통계·사건·bag SHA를 담는다. 기존 GT 양쪽50ms 이내 보간, circular yaw, lag 최적화 없음 정책을 재사용했다. PF 오차는 발행시각 기준이며 추정 유효시각 오차와 공간 오차를 분리하지 못한다.

## 확인된 원인과 미확인 가설

- 확인된 준비 실패 원인: Berlin 자산 누락. 복원 뒤 초기화는 성공했다.
- 확인된 동적 현상: PF 출력률 저하·TF age 거부·추정 오차가 말기 인식보다 먼저 발생, 정지 없이 벽 충돌. 저장 기록의 분석은 재현 가능하지만 이번에 충돌 자체를 새 주행으로 재현한 것은 아니다.
- 다음 조사 경로: EKF 입력→PF 계산/TF stamp→scan 변환의 시간 차이, 동적 yaw/위치 오차, 속도 모델 과도응답. 성공 환경의 같은 시계열과 대조해야 한다.
- 미확인: CPU 경합이 주원인인지, 인식1개가 회피 경로를 바꿨는지, 시작점/경로·PF 난수 변동이 충돌을 결정했는지. PF의6.7초 PP 충돌은 동일 원인 증거가 아니다.
- 새 설치 오류는 미발견: 주요 source/install, 최신 speed estimator, 지도4개 지문은 검사 범위에서 일치. A 성공 원본이 없어 환경 동일성은 여전히 미확인이다.

## 팀장/A/PF 담당자에게 필요한 자료

**성공 gate01 또는 팀장3랩의 실제 결과 폴더와 실행 컨테이너** 기준으로 요청한다. 경로가 다르면 실제 경로·SHA256을 함께 제공해야 한다. 수업 소스나 큰 bag의 공개 Git 업로드가 아니라 팀 내부 전달을 요청한다.

1. docker inspect의 Image ID/실행 인자, image inspect ID/RepoDigests, overlay 환경, /proc/<pid>/cmdline, ros2 pkg prefix particle_filter/state_estimation/perception_cpp/adp_mppi_racer: 동일 SHA인데 다른 실행본인지 판별.
2. /home/misys/forza_ws/race_stack/particle_filter/particle_filter/particle_filter.py 및 particle_filter/config/localize.yaml, install의 실제 파일/지문·런타임 dump: particle/range/angle/dispersion/stamp 비교.
3. 같은 stack의 state_estimation/config/ekf_gt_free.yaml, state_estimation/state_estimation/speed_estimator.py, 설치본·dump와 frenet_odom_republisher 소스/설정: motion 입력과 PF 보정 대조.
4. perception_cpp/src/detect.cpp와 설치 detect 지문·tf_source/pf_frame/scan_frame/max_tf_age/pf_lead_s 값: TF fallback 비교.
5. stack_master/maps/berlin의 berlin.png/berlin.yaml/global_waypoints.json/speed_scaling.yaml 성공 당일 지문, MPPI binary SHA·extra_params.yaml·live params: 과거 증거와 당일 설정 연결.
6. 성공 결과의 init_log.json/base.log/mppi.log/race.log/trace.csv/run.json, bag/graph·PF/EKF/GT/scan/TF header와 receipt 기록: 같은 출발시각부터 비교. A placements_observed=4의 정의도 필요.
7. 당시 docker stats/pidstat/호스트 부하·스레드/RViz 기록: CPU 가설 검증. 없으면 미보존으로 명시하고 다음 비교 시 수집.

PF 담당자에게는 default/lite 실행 당시 PF/localize 설치 지문·전체 dump·overlay·PP 설정·지도 지문과 scan/EKF/TF 원본, CLI override 외 로컬 변경 여부가 필요하다. ps 평균105%만으로 B 충돌 순간 CPU 병목을 확정하지 않는다.

## 재개 조건과 전달 문안

설치 오류가 확인되면 기존 환경/지문을 먼저 보존하고 격리 환경에서만 수정한 뒤 새 /evidence/smoke-base-r2로3랩을 재시험한다. PF lite·속도 하향·MPPI/GroupPlanner/gap_close/안전 마진/Gym/race_manager는 바꾸지 않는다. 기준 통과 전 baseline=false, 통과 뒤에도 zero relay 확인 필요.

A가 이미25판을 수행했으므로 팀장과 B 중복 시험의 목적·필요성을 합의하기 전 본시험을 실행하지 않는다. gate.json의 duplicate_matrix_authorized=false 및 runner 별도 검사로 고정했다. 기존 NOISE_TEST_PLAN.md의 명령도 이 조건을 충족한 후에만 사용한다.

> 팀장/A: B 원시 분석에서 PF14.95Hz, scan78.40Hz, TF 폐기 경고 최소10회가 확인됐습니다. 위치오차.5m 초과는 출발.945초, 장애물 인식1개는9.257초로 추정 오차가 먼저였습니다. 충돌 전 정지/shield는 없었습니다. 주요 소스/설치본4쌍은 일치해 새 설치 오류는 못 찾았고 재시험은 보류했습니다. 성공 gate01의 환경 파일·지문·원본 기록을 요청합니다. A의25판과 B 중복 시험 필요성도 먼저 결정 부탁드립니다.

> PF 담당자: 공개 .7 결과는 PP·초기 위치·오차 계산이 B와 달라 동일 원인으로 합산하지 않았습니다. 실제 PF/localize 설치 지문·전체 params·로컬 변경 여부와 scan/EKF/TF 기록을 요청합니다. lite/속도 하향은 적용하지 않았습니다.

메시지는 문안만 작성했으며 자동 발송하지 않았다. 현재12/8 완료를 확약할 수 없고 성공 환경 자료 확인이 선행되어야 한다.

## 재분석 명령

전용 컨테이너에서 ROS humble 및 race_stack/install을 source한 뒤 실행한다. 원본 SQLite bag은 읽기 전용 연결로 연다. 원시 메시지·지도는 공개 산출물에 넣지 않는다.

```bash
python3 /tools/baseline_diagnose.py /evidence/smoke-base-r1 --out /tools
```


## 후속 로컬 기준 주행 복구 (2026-12-06)

[복구 결과 및 재현 자료](baseline-repair/README.md): PF1000/rm·전용 컨테이너 완전 재기동으로 seed1/1/2/3의4판 연속3랩 무충돌 및 별도 새 컨테이너 재현을 확인했다. zero relay는1/2판 성공이며 시계 역행·일시 정지·느린 랩은 잔여다. 과거 실패 기록과 공식 gate는 유지하며 공식 노이즈 시험 재개 승인을 의미하지 않는다.
