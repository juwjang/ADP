# Berlin 예비 주행 전 담당자 인수 요청

이주환의 A 환경에서 실제 Berlin 기하 검증이 끝났습니다. 488점·48.783921070650806 m에서 두 C++ 버전의 출력은 바이트 동일했고 Python과 비교한 곡률 최대 절대오차는 5.55e−17이었습니다. 현재 P2 기준은 A `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`, B `3325577bc20257c2d57f977ed04bb8ed22474734`입니다. 폐루프 및 ROS 전체 40 Hz 실측은 0회입니다. [감사 기록과 데이터 흐름도](AUDIT.md)

### 성호님 · B 노드 및 벤치마크

- 최종 인수용 B SHA, 대응 A SHA, overlay/바이너리 지문 및 Step 4 이후 변경 범위를 부탁드립니다. 전체 Python/C++ 노드 차등의 동일 입력·초기화·최종 명령, H3 주입 시 실제 /drive 정지와 latch/reset 후 발행, escape 진입·해제 경계, 장시간 센서 부하·stale/누락 시 동작을 확인할 로그가 필요합니다.
- 성능 기록은 해당 입력 sequence와 callback ID, 같은 monotonic clock의 수신/ready·콜백 진입·publish, 미발행 사유, shield와 escape 분기를 연결해 주세요. 기존 callback_ms에는 발행 후 bookkeeping이 들어가며 발행되지 않은 콜백은 빠집니다.
- seed 2026의 lap 2·4, 2030의 lap 1, 2031의 lap 6·9에서 5개 요청에 4개가 배치됩니다. raw/tracked 관측 수와 실제 배치 수를 구분하고, run별 spawner 로그에서 공통 lap의 후보 ID 순서까지 대조해 주세요. 시도 실패나 배치 미달도 남겨 주세요. [예상 배치](configs/placement-schedule.csv)

### 상태 추정 담당자 · noisy odom/IMU

현 EKF는 `/car_state/odom_GT`의 vx·vy, Gym이 모사 상태에서 만든 `/vesc/sensors/imu/raw`의 yaw·wz를 사용합니다. EKF는 제어 속도뿐 아니라 PF motion update에도 입력됩니다. 허용 센서 공급자·토픽·메시지 타입, frame/TF·축·단위·시간원·QoS·covariance, 실제 노이즈 설정과 seed 정책을 공유해 주세요. 정지 상태 메시지와 EKF 입력 마스크/출력 덤프를 함께 부탁드립니다. 기존 robot_localization EKF에 올바른 입력을 지정할 수 있으면 launch/YAML 변경으로 충분합니다. scorer는 기존 GT를 유지하고 EKF 소비자에만 변경을 적용해 주세요.

### Perception 담당자 · 검출 TF

Gym은 실제 pose를 `map → car_state/base_link`로 발행합니다. detect는 `/scan`의 frame인 `car_state/laser`를 map으로 변환합니다. PF가 내는 `map → laser`는 다른 frame이며 0.27 m 보정도 확인이 필요합니다. 각 노드의 TF authority, 실제 scan stamp transform, 최신 TF fallback 및 TF 소실 동작, static extrinsic을 확인해 주세요. GT transform을 격리한 상태에서 검출의 raw와 tracking의 장애물 좌표가 추정 pose에만 의존하는 근거가 필요합니다. 검출 TF를 얻지 못한 상태에서 identity로 처리한 데이터는 유효 관측과 구분해 주세요.

### 공동 인수 시점

인수용 커밋과 센서/TF 경로가 확정되면 이주환이 고정 build의 설정·OFF 회귀를 확인합니다. 평가용 Berlin 지도 지문, 고정 초기 pose·PF 수렴 기준, 배치 수 미달 채점 원칙을 합의한 뒤 세 군의 30초/1랩 예비부터 진행합니다. 주행 중 GT는 채점 장치에만 두고, 준비 단계의 PF/GT 확인은 컨트롤러 시작 전에 종료합니다. [단계별 예산 및 계획](AUDIT.md#4-216회-예산과-단계별-제안)
