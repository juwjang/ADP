# Berlin 무노이즈 기준 주행 로컬 복구 결과 — 2026-12-06

공개 정리 검증일: 2026-12-07. [GitHub 재현 안내](https://github.com/juwjang/ADP/blob/주성호/b-noise-followup-20261203/baseline-repair/README.md)

## 판정

개발용 최소 복구 검증을 충족했다. 원래 PF 구현에서 입자 수를 3000→1000으로 줄이고 매 시험 격리 컨테이너를 완전히 재기동한 조건으로 seed 1, 1, 2, 3의 **4판 연속 3랩 무충돌**을 확보했다. 저장한 실행 파일을 별도 컨테이너에 복원한 relay 없는 시험도 성공했다. zero relay는 첫 판 실패, 재시험 성공으로 **1/2판 성공**이며 안정성이 입증됐다고 확대하지 않는다.

일부 랩은 12.9~13.3초로 팀장/A의 약 11.5~11.7초보다 느리다. 성공 판에도 주행 중 stop=1/속도0 명령이 일시적으로 있었다. 따라서 정지 없는 정상 성능, 장애물 대응 또는 공식 운영 안전성을 복구했다고 주장하지 않는다. 공식 gate와 duplicate_matrix_authorized=false는 변경하지 않았으며 25판 noise matrix 및 비공개 평가는 실행하지 않았다.

## 공개 정리에서 추가 검증한 범위

30개 완료 summary를 실제 run.json·race_result JSON과 대조했다: 완주7, 충돌22, 준비실패1. 서로 다른 진단 조건이므로 7/30을 성공 확률로 해석하지 않는다. 3랩 완료 후 충돌한 p2-p1000-rm-02도 실패다. 4연속은 전체 순서23~26이며 새 컨테이너 no-relay 성공(28번)은 별도다. zero relay는27번 실패,29번 성공이다. 전체 순서와 원시 증거 지문은 experiment_results.json 및 environment_manifest.json에 있다. PF seed는 고정·기록하지 않았다. MPPI seed, 장애물 seed2030, noise seed1001과 구분한다.

이 문서는 로컬 보고서의 공개용 파생본이다. 로컬 원본은 보존했다. 재현은 이 폴더의 README.md·reproduce.sh를 사용한다. 원본 소스·runtime-files.tar.gz·빌드 산출물·패치는 공개 범위를 확정하지 못해 업로드하지 않는다. 허가된 사본과 이미지가 없으면 이 공개 폴더만으로 주행을 재현할 수 없다.

완전 재기동은 매 판 전용 Docker 컨테이너 전체 restart로 Gym/PF/EKF/MPPI·relay·DDS 참여 프로세스와 daemon을 종료 후 새로 시작하는 것이다. 호스트 Docker/WSL 또는 시스템 시계를 재시작/수정한 것은 아니다. 초기 pose는 (0.465,0.303,-0.194), 전송 후1초 대기, 위치.1m/yaw.05rad 기준2초 유지, 재전송 최대4회다. **출발 전 수렴 검사는 시험 장치가 GT를 사용한다. 출발 후 GT를 제어 입력으로 사용하지 않는다.**

RViz는 launch에 남아 있으나 display 연결 실패로 종료됐다. 의도적으로 비활성화한 개선이 아니다. rosbag/trace/계측 recorder·CPU logger와 PF viz=1은 유지했다. PF·EKF·speed_estimator·EV2 harness 원본/최종 해시는 같고 PF YAML 및 Perception 계측 소스/바이너리는 다르다. launch wrapper와 clock shim은 철회했다. 카운터 재빌드 및 계측/스케줄링 부하가 남아 있어 PF1000과 restart의 개별 인과 효과를 입증하지 못했다.

완료: 특정 환경 반복 완주·새 컨테이너 재현. 부분 완료: zero relay·갱신/시간 정렬 안정성·일시 정지/느린 랩. 미확정: 단일 충돌 원인·변경별 인과 효과·장애물 주행 안정성·노이즈 내성. 미승인: 팀 공식 PF1000 채택·A/B 운영 결선·25판 재개·최종 Berlin 평가.

## 재현된 최종 환경

- 원본 스냅샷 이미지: `sha256:fcb5c931246928a30ef3a70a2a6f5dbaa53acd6ec8d199513033320b2b2ca96d`.
- 팀장 시험 kit: `251497251b65fee4d574e0648843b61eba2877a6`, 읽기 전용 `/kit`.
- Berlin, pose_source=pf, 장애물0, 배율0.7, 설정C, gap_close=.05, bounds_margin=.08, K1024/T30 유지.
- PF 원래 소스 SHA256 `3cb9be6d38fb6b77723eb58d5da66c58fea08cb9210c0f5e712a36ba5f261fa0`; 1000/rm, angle_step9, variant2, 분산 .02/.01/.10.
- EKF50Hz 및 speed_estimator 원본 유지: time_constant=.12, speed_gain=.97, pf_gain3, velocity_variance=.01.
- native ROS/system clock 사용. /clock wrapper, libc/rcutils preload, scan-sync, sensor-offset-motion, 분산 조정, log-likelihood 수정은 최종 환경에 적용하지 않는다.
- Perception은 실제 scan 처리 카운터만 추가. TF 허용 age=.10, lead=.04, offset=.27 등 판단 로직과 임계값은 원본.
- CPU/실시간 우선순위 및 호스트 설정 변경 없음. 실행 시 OPENBLAS_NUM_THREADS=1. 격리 bridge/private IPC, shm1GB, CPU/메모리 제한 없음.

## 반복 및 재현 검증

|시험 ID|seed|relay|랩타임(초)|충돌|
|---|---:|---|---|---:|
|p1-clean-native-p1000-01|1|False|11.969 / 12.910 / 11.608|0|
|p1-clean-native-p1000-repeat1|1|False|11.599 / 12.869 / 11.610|0|
|p1-clean-native-p1000-seed2|2|False|11.618 / 11.540 / 13.014|0|
|p1-clean-native-p1000-seed3|3|False|11.628 / 13.055 / 11.642|0|
|p7-reproduced-no-relay-01|1|False|13.315 / 11.678 / 13.319|0|
|p7-reproduced-zero-relay-repeat1|1|True|11.579 / 13.229 / 11.610|0|

첫 zero relay `p7-reproduced-zero-relay-01`는 첫 랩 벽 충돌했다. 누락하지 않았으며 원시 bag/trace/로그가 experiments/에 남아 있다. 새 컨테이너의 relay 없는 대조 시험은 성공했다. 실패 relay의 3317쌍에서 yaw-rate 차이는 0, recorder 수신 차 p95 1.508ms/p99 2.404ms/max39.590ms였다. 이 차에는 DDS·recorder 스케줄링이 포함된다. relay 자체 callback p95 .566ms, received=published=3346이었다. 값 변조는 발견하지 못했으나 실패 원인은 미확정이다.

## 최종 진단

아래 오차와 발행률은 recorder monotonic clock 영역으로 오프라인 정렬한 전체 주행 구간이다. 온라인 메시지는 수정하지 않았다. header-(ROS receipt-monotonic receipt) 변환을 사용하고 receipt-header가 [-20,200]ms 밖인 모호한 표본은 제외했다. GT 보간 양쪽 bracket은 50ms 이하, yaw는 원형 보간이다. 원래 header-only 결과도 각 summary에 보존했다. 실제 정지/시계 문제를 이 분석으로 숨기지 않는다.

|시험|PF RMSE/p95(m)|yaw RMSE(rad)|PF 실제 수신Hz|모델/EKF RMSE(m/s)|callback p95/p99/max(ms)|
|---|---|---:|---:|---|---|
|p1-clean-native-p1000-01|0.132 / 0.219|0.032|47.22|0.109 / 0.218|16.19 / 18.23 / 348.31|
|p1-clean-native-p1000-repeat1|0.116 / 0.191|0.029|47.85|0.105 / 0.208|16.24 / 18.62 / 36.45|
|p1-clean-native-p1000-seed2|0.121 / 0.193|0.030|46.25|0.110 / 0.209|15.70 / 18.33 / 39.73|
|p1-clean-native-p1000-seed3|0.124 / 0.189|0.031|48.10|0.112 / 0.221|14.94 / 17.14 / 27.62|
|p7-reproduced-no-relay-01|0.129 / 0.208|0.032|45.20|0.106 / 0.206|16.64 / 19.53 / 345.54|
|p7-reproduced-zero-relay-repeat1|0.140 / 0.219|0.034|47.00|0.112 / 0.225|16.78 / 19.23 / 24.42|

PF 잠정 RMSE .1m 목표는 미달이다. p95 .2m 목표는 일부 판에서 미달, 30Hz 목표는 성공 판 모두 충족했다. 기존 smoke-base-r1의 충돌 전 PF RMSE .347m/14.95Hz와는 실행 시기·구간이 달라 엄밀한 동일 실험으로 합산하지 않는다. P0 원래3000/rm의 두 추가 시험도 충돌했고 header 기준 PF는 약21~22Hz였다.

|시험|선택 scan / TF 수용|실제 age 폐기|정확시각 TF / fallback|TF stamp→recorder p95/max(ms)|
|---|---|---:|---|---|
|p1-clean-native-p1000-01|1498 / 1498|0|18 / 1480|47.22 / 66.91|
|p1-clean-native-p1000-repeat1|1503 / 1503|0|0 / 1503|40.51 / 74.41|
|p1-clean-native-p1000-seed2|1525 / 1525|0|27 / 1498|43.48 / 67.32|
|p1-clean-native-p1000-seed3|1523 / 1523|0|13 / 1510|44.88 / 62.59|
|p7-reproduced-no-relay-01|1474 / 1474|0|9 / 1465|46.35 / 58.98|
|p7-reproduced-zero-relay-repeat1|1483 / 1483|0|2 / 1481|49.59 / 94.99|

카운터는 detect 프로세스 전체 수명에서 실제로 선택·처리한 scan 기준이며 모든 수신 scan 개수와 다르다. 성공 판의 unavailable/frame_drop도 모두0이다. TF age 통계는 전체 수명에서 PF map→laser stamp부터 recorder 수신까지이며 Perception lookup 시점의 정확한 age 통계는 아니다. 모호한 clock-step 표본 제외 수는 로컬 final_metrics.json 및 공개 verified_metrics.json에 명시했다. 대부분 latest-TF fallback을 사용하므로 정확시각 변환이 해결됐다고 주장하지 않는다.

성공 판 모두 실제 인식 장애물 n_obs=0, shield=0, forced_stop=0이었다. 주행 중 stop=1 표본은 각각31/30/64/32/87/41개였다(원본 trace 순서). 시스템 시계 역행과 일시 정지의 인과관계는 미확정이며, 느린 랩과 함께 추가 조사 대상이다. 실제 drive 수신률은 약37.3~38.3Hz, PF CPU는 한 코어100% 기준 평균 약81.7~88.0%였다.

주행 중 graph snapshot에서 단일 /drive publisher=mppi_racer를 확인했다. GT 구독은 recorder·오프라인 비교·scorer에 한정됐고 PF/EKF/speed_estimator/Perception/제어기는 GT를 구독하지 않았다. EKF 입력은 /estimated_speed/odom 및 원본 IMU 또는 zero relay IMU였다. 실제 K/T/gap/margin/배율/PF 설정을 parameters.json에서 검사했다.

## 확인된 기여와 미확정 원인

1. **입자 수 감소의 계산 부하 개선**: 원래3000/rm 두 판은 충돌, 1000/rm은 초기에도 한 번 완주했으나 다음 판은 충돌했다. 이후 native clock+완전 재기동 조건에서4판 연속 성공했다. 최종 동일 재현 환경에서 입자 수만3000으로 되돌린 `p7-clean-ablation-p3000-01`은 첫 랩 충돌, PF11.15Hz, callback p95 57.19ms/max140.80ms였다. 1000개로 원복했다. 실행 부하 변동과 PF 난수가 있어 단일 근본 원인이나 일반 성공률로 단정하지 않는다.
2. **시계 역행 실측**: ROS receipt와 monotonic receipt의 오프셋 변화가 반복됐다. 동일 header timestamp 구간이 겹쳐 일부 header-only PF 최대오차가1~4m로 커지는 분석 문제가 있었다. 오프라인 시간영역 분리 후 성공 판 최대오차는 약.24~.35m였다. 시스템 시계 자체는 수정하지 않았다. ROS 시간 공급을 바꾼 진단들은 실패하여 최종에서 제외했다.
3. **수치 underflow 확인**: RangeLib variant2는 광선별 likelihood를 직접 곱한다. double underflow와 균등가중치 리셋을 재현했고, 로그영역 동등 계산의 단위 시험3개를 통과했다. 주행은 해결하지 못해 원복했다. 모든 실패의 공통 선행 사건은 아니었다.
4. **프로세스 잔류 확인**: 회전 분산 시험 이후 Gym 하나가 종료 중 남아 다음 log-likelihood 두 판과 공존했다. CPU tick은 거의 증가하지 않았고 실제 센서 발행 지속은 입증하지 못했다. 이전 대부분 실패에는 없었다. 매 시험 전체 격리 컨테이너 재시작 및 Python argv까지 검사하는 사전 guard를 재현 절차에 포함했다.
5. **설정/동기화 변경의 한계**: PF scan-sync/queue, 센서 offset motion, 분산 변경, PF speed feedback 제거, covariance 변경은 반복 완주를 해결하지 못해 모두 원복했다. 현재 성공 환경은 원본 추정 알고리즘과 원본 제어기를 사용한다.

## 전체 시도 보존

각 행은 완료 summary가 있는 실제 시도다. setup_error 및 부적합 시험도 삭제하지 않았다. 상세 설정 지문·원시 증거는 experiments/<ID>*와 experiment_results.json에 있다.

|ID|결과|완료 랩|비고|
|---|---|---:|---|
|p0-original-01|collision|1|original_reproducibility|
|p0-original-02|collision|0|original_reproducibility_second|
|p2-p1000-rm-01|laps_done|3|particles_only_reduce_compute|
|p2-p1000-rm-02|collision|3|seed1_repeat_particle_only_repair|
|p2-p1000-glt-01|collision|0|range_method_only_after_particle_reduction|
|p3-clock-p1000-rm-01|setup_error|0|process_local_clock_continuity_vs_failed_p1000_rm|
|p3-rosclock-p1000-rm-01|collision|0|ROS_sim_clock_only_avoid_host_clock_steps; /clock parameter precedence/중단 영향: 유효 기준주행으로 합산 금지|
|p3-rosclock-p1000-rm-02|collision|0|retry_after_host_suspend_during_prior_run; /clock parameter precedence/중단 영향: 유효 기준주행으로 합산 금지|
|p3-rosclock-yaml-01|collision|0|clock_continuity_with_preserved_launch_overrides; /clock parameter precedence/중단 영향: 유효 기준주행으로 합산 금지|
|p3-rosclock-lastparam-01|collision|0|steady_ROS_time_with_strict_zero_obstacle_preflight|
|p3-scan-sync-01|collision|0|scan_aligned_odom_unique_update_consistent_state_timestamp|
|p3-rcutils-p1000-rm-01|collision|0|ROS_clock_continuity_without_DDS_or_simtime_changes|
|p3-rcutils-queued-sync-01|collision|0|bounded_scan_buffer_waits_for_EKF_right_bracket|
|p3-sync-profile-01|collision|0|measure_callback_and_MCL_bottleneck|
|p4-no-pf-feedback-01|collision|0|remove_PF_speed_positive_feedback|
|p4-velocity-variance-01|collision|1|reduce_EKF_velocity_measurement_lag_from_model|
|p2-dispersion-x008-01|collision|1|longitudinal_particle_support_for_acceleration_lag|
|p2-dispersion-xy008-01|collision|0|map_Y_particle_support_after_X_only_initial_improvement|
|p3-laser-motion-only-01|collision|0|laser_reference_point_motion_without_scan_sync|
|p2-dispersion-theta002-01|collision|0|angular_proposal_width_vs_measured_odom_increment_error|
|p2-log-weights-01|collision|1|prevent_sensor_likelihood_product_underflow|
|p2-log-weights-p2000-01|collision|0|particle_support_vs_compute_cost_with_stable_likelihood|
|p1-clean-native-p1000-01|laps_done|3|full_process_restart_native_clock_reference|
|p1-clean-native-p1000-repeat1|laps_done|3|independent_restart_repeat_seed1|
|p1-clean-native-p1000-seed2|laps_done|3|independent_restart_seed2_validation|
|p1-clean-native-p1000-seed3|laps_done|3|independent_restart_seed3_validation|
|p7-reproduced-zero-relay-01|collision|0|saved_candidate_reproduction|
|p7-reproduced-no-relay-01|laps_done|3|saved_candidate_reproduction|
|p7-reproduced-zero-relay-repeat1|laps_done|3|saved_candidate_reproduction|
|p7-clean-ablation-p3000-01|collision|0|restore_original_particle_count_only_after_candidate_validation|

추가 비주행 실패: `p3-rcutils-sync-01`은 컨테이너 종료로 시작하지 못했다. 재현 컨테이너 최초 생성은 inherited /bin/bash 진입점 오류(exit126)로 시험 전 종료됐으며 `repro-entrypoint-failure.json` 및 이름을 변경한 실패 컨테이너에 보존했다. entrypoint 수정 후 별도 컨테이너 복원·주행을 검증했다. clone exit255/OOMfalse와 플랫폼 승인 검토 사용량 제한에 따른 중단도 있었으며, 중단을 주행 성공/실패로 합산하지 않았다.

## 변경 파일·검증·재현

실제 최종 기능 설정 변경은 PF source/install localize.yaml의 max_particles=1000뿐이다. detect.cpp 및 설치 detect 바이너리는 카운터 계측 변경이다. 원본/변경본 diff는 patches/, 정확한 복원 파일10개는 successful_config/runtime-files.tar.gz, SHA256은 runtime-manifest.json에 있다. Gym/race_manager/지도·waypoint/MPPI 파일25개의 원본 스냅샷과 지문 일치를 protected_files_comparison.json으로 확인했다. 공식 컨트롤러를 재빌드하거나 변경하지 않았다.

실제 수행 검증: PF scan/offset 보간 단위 시험5개, 로그영역 likelihood 수치 시험3개, Python 구문검사, detect 카운터 빌드, 실제 파라미터 및 graph 검사, 새 컨테이너 파일 복원·보호 파일 지문검사·실주행. 철회한 코드의 단위 시험 성공을 최종 주행 안정성 증거로 대체하지 않는다.

다른 PC의 재현 절차는 [README.md](README.md)를 따른다. REPAIR_BUNDLE, KIT_DIR, OUTPUT_ROOT를 해당 PC 경로로 지정하고 공개 reproduce.sh를 실행한다. 허가된 원본 이미지와 비공개 입력 묶음이 필요하며 지문 불일치 시 실행하지 않는다. 원래 로컬 실행기는 보존했다. 앞서 언급한 patches/, successful_config/, experiments/는 비공개 로컬 묶음 내부 경로이며 공개 저장소에 포함하지 않는다.

원본 snapshot과 성공 컨테이너의 base launch·EKF launch·overlay 설정 유틸리티 6개 지문도 일치했다. environment_manifest.json의 launch_and_overlay_fingerprints에 기록했다. 이번 공개 wrapper 검증은 문법·입력 preflight·격리된 설정 적용/복원까지이며 실주행을 다시 수행하지 않았다.

## 팀에 확인할 사항과 다음 시험 조건

- A/팀장 성공 환경의 Docker 이미지 digest, 실제 PF·EKF·speed_estimator 소스/config, CPU·WSL 시간 동기화 정보와 gate01 원시 로그를 비교하면 원인 분리에 도움이 된다. 현재 자료 부재를 이유로 로컬 시험을 중단하지 않았다.
- PF 담당자에게 underflow 재현과 낮은 갱신률 증거를 검토 요청할 수 있으나, 본 세션에서는 외부 메시지를 보내지 않았다.
- zero relay1/2 성공, 일시 stop 명령, 시계 역행 및 느린 랩은 미해결 사항이다. 추가 안정성 시험은 이 항목의 목적을 명시한 별도 시험으로 진행해야 한다.
- 본 결과는 개발용 반복 완주/재현 증거다. 공식 노이즈25판 재개에는 팀장의 별도 승인과 중복시험 판단이 필요하다.

## 로컬 실험 당시 공식 Git 보존

작업 전후 로컬/원격 주성호 HEAD 모두 `1713f24470bbdc1635e483ecbcc33c4a5e5559d2`로 일치했다. 작업 상태는 기존 `?? .refs/`만 유지됐다. Git staging/commit/push/merge/reset/clean은 수행하지 않았다. 공식 보고서와 gate도 수정하지 않았다. 모든 신규 산출물은 `$REPAIR_BUNDLE/`에 저장했다.


## 이번 공개 반영 범위

이번 후속 요청은 문서·집계·재현 보조 도구와 상위 보고서 링크의 commit/push를 승인했다. 위 Git 미변경 기록은 이전 로컬 실험 당시 사실이다. 운영 소스와 gate.json은 계속 보존한다. 실제 gate 키는 baseline_smoke_passed=false 및 duplicate_matrix_authorized=false다.
