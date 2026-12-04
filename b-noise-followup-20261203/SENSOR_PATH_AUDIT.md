# B 센서·TF 입력 경로 확인

2026-12-04 · 격리 컨테이너 실제 graph와 설정/소스 감사 · 공식 운영 인수 아님

## 실제 경로

smoke-base-r1 주행 중 mppi publisher가 있는 graph 표본들의 합집합을 sensor_graph_summary.json에 보존했다. 정지 relay 감사는 stationary-relay-r1로 별도 기록했다.

| 입력/출력 | 확인된 공급자 → 소비자 / 의미 |
|---|---|
| /vesc/sensors/imu/raw | Gym bridge → EKF(원래 smoke), relay·기록기(주입 환경). sensor_msgs/Imu |
| /b_noise/imu | b_imu_noise_relay → ekf_filter_node. 정지 감사의 실제 imu0 parameter와 graph로 확인 |
| EKF imu0_config | 15축 중 yaw rate(vyaw, index11)만 true. orientation yaw·linear acceleration은 사용하지 않음 |
| /estimated_speed/odom | speed_estimator → EKF odom0. 마스크 vx/vy만 true |
| speed_estimator | /drive 명령 모델 + /pf/viz/inferred_pose 윈도 속도 보정. 실제 pf_gain3, window.2s, time_constant.12, speed_gain.97. 최신 팀장 파일과 일치 |
| /early_fusion/odom | EKF → PF, frenet_odom_republisher, detect 및 기록기 |
| PF motion update | 실제 odometry_topic=/early_fusion/odom. 소스 odomCB가 EKF pose의 연속 차분을 차량좌표로 변환하고 update 호출; twist.x는 current_speed에 저장 |
| /car_state/odom | frenet_odom_republisher → mppi_racer·tracking·기록기. 구독 사실과 실제 MPPI 속도 callback 소비를 소스에서 함께 확인 |
| /car_state/pose | PF 선택의 republisher 경로 → 제어기. 초기화 뒤 PF 추정값 사용 |
| /drive | 주행 graph에서 mppi_racer publisher1개. bridge·speed_estimator·기록기가 소비 |

현재 제어 속도 경로는 Gym 센서 Odom을 직접 사용하지 않는다. sensor Odom 주입 대규모 주행은 수행하지 않았다. /estimated_speed/odom 직접 주입은 명령·PF 보정 모델의 출력 교란이므로 실제 평가 센서 Odom 잡음 시험과 다르다. IMU/PF 오차 영향까지 없다는 뜻은 아니다.

## GT 구분

주행 중 /car_state/odom_GT 소비자는 scorer·speedcmp·b_noise_recorder, /car_state/pose_GT는 ev1_posecmp·b_noise_recorder였다. 제어기/EKF/PF/detect가 이 GT 토픽을 직접 소비하는 것은 관찰되지 않았다. 출발 전 하니스의 PF 초기화 확인은 GT를 읽으며, 주행 시작 후 해당 확인 프로세스는 종료된다. GT를 평가·기록에 쓰는 범위와 분리한다.

Gym의 IMU 및 scan은 시뮬레이터가 합성하는 센서다. 센서 생성 자체를 GT 구독 누수라고 분류하지 않는다. 이번 결과는 조사한 실제 토픽·deployed source 범위의 감사이며 모든 숨은 의존성 또는 실차 센서 독립성을 인증하지 않는다.

## TF와 시간

지정 패치 detect는 tf_source=pf(기본), pf_frame=laser, scan_frame=car_state/laser, laser_offset_x=.27, pf_lead_s=.04, max_tf_age=.10을 사용한다. scan stamp의 map←laser를 먼저 조회한다. 실패 시 최신 TF를 조회하되 stamp 차이가 .10s를 넘거나 zero stamp이면 scan을 폐기한다. identity 변환으로 대체하지 않는다. 유효 EKF odom이 있으면 .04s 외삽 보정을 적용한다.

정지/주행 기록에서 map→laser 프레임을 관찰했고, 배포 PF 소스의 sendTransform은 이 child를 발행한다. Gym의 car_state 계열 TF와 구분한다. 설치된 rclpy는 callback에 publisher MessageInfo를 전달하지 않아 per-message GID로 authority를 직접 연결하지 못했다. source·runtime frame·publisher graph를 조합한 확인이며 이 한계를 숨기지 않는다. 처음 시도한 2인자 callback은 TypeError로 실패해 해당 감사 기록을 보존하고 1인자 callback으로 재시험했다.

smoke에서는 'TF too far from scan time'(.102~.196s 예시) 경고와 일부 odom stale 경고가 나왔다. 이는 실제 scan 폐기 분기 근거다. 원인을 TF authority 오류나 PF 지연으로 단정하지 않는다.

## 환경과 설정 차이

기존 이미지에 Berlin stack 자산이 없어 첫 준비가 실패했다. 호스트에 보존된 PNG/YAML/global_waypoints.json/speed_scaling.yaml의 지문을 A 과거 증거와 대조한 뒤 전용 컨테이너에만 복원했다. team source SHA는 유지했다. 기존 adp-cpp2-dev와 공식 소스는 변경하지 않았다.

실제 PF 설정은 max_particles3000, range_method rm, rangelib_variant2, angle_step9, motion dispersion(.02,.01,.1), use_sim_time false다. PF 담당자의 새 `20738b530ac112f654d6970c8aac742ba55fbb7b` 측정에도 기본 PF의14~24Hz와0.7배율 충돌이 보고된다. 환경·제어기·오차 집계가 다르므로 B 결과와 합산하거나 원인을 확정하지 않는다. lite 설정이나 속도 하향을 임의 적용하지 않았다.

smoke의 MPPIRacer 전체 parameter dump는 timeout이었다. 보존 extra_params.yaml과 동일 바이너리를 무입력 domain74에서 조회해 K1024/T30/dt.05/seed1/gap_close.05/bounds_margin.08/ST substeps2를 확인했다. 이는 당시 주행 중 dump 완료를 대신 주장하는 것이 아니다. 후속 도구는 작은 batch request로 개선했다.

## 잔여 및 팀장 요청

성공한 팀장/A smoke의 PF 소스·localize.yaml·입력주기·센서/EKF/TF 파라미터와 이미지/바이너리 지문이 필요하다. 현재 baseline 실패 원인이 해소될 때까지 본 노이즈 주행을 보류한다. 공식 GT-free/최종 Berlin 운영 승인과 별도 개발용 감사다.
