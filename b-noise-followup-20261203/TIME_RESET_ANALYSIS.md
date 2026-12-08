# B 시간 역행·일시 정지 분석 — 2026-12-07

GitHub 원본: [보고서](https://github.com/juwjang/ADP/blob/주성호/b-noise-followup-20261203/TIME_RESET_ANALYSIS.md)

## 결론

**일시 정지의 직접 제어 분기는 pose receipt stale(0.5초)로 판별됐다.** 같은 실행에서 시스템/ROS 시각이 뒤로 이동하고 센서·EKF·PF/republisher 수신이 함께 끊기는 동안, steady clock을 쓰는 제어기는 계속 동작하여 pose stale 정지를 발행했다. 동일 실행기에서 분리한 timer 진단도 default ROS timer 공백과 steady timer 연속 동작을 재현했다.

다만 시스템 시각을 바꾸는 정확한 주체는 미확정이다. 호스트 시간 환경을 수정하지 않았으므로 **해결 완료가 아니다**. 또한 과거/신규 zero 충돌 두 판의 주행 중에는 clock step 및 stop이 없었다. 이 시간 문제를 zero 충돌의 공통 근본 원인으로 주장하지 않는다.

## 코드 분기 확인

고정 kit2514972의 `noise_test_1203/src/c++2/cpp/src/control_core.cpp`:

- 125~127행: fault이면 stop 명령, planner/pose/velocity 미준비이면 명령 없음, `now - pose_time > state_timeout`이면 stop 명령.
- 상태 timeout 기본값은 `cpp/include/control_core.hpp:11`의 .5초. 실제 runtime 설정도 동일하다.
- 198행의 exception은 fault를 유지하여 후속 control도 계속 stop. 이번 정지들은 후속 정상 명령으로 돌아왔으므로 해당 영구 fault 경로와 다르다.
- `ros/adp_mppi_racer/src/node.cpp:16,70,80`에서 pose receipt 및 control 시간 모두 steady_clock이다. 메시지 header 시간과 비교해 stale을 판단하는 코드가 아니다.
- odometry callback은 속도만 전달하며 이 제어기에는 별도 odom stale 판정이 없다. shield=0만으로 stale을 배제해서는 안 된다. 초기 입력 미준비와 stop 발행도 다르다.

실제 설치된 frenet_odom_republisher는 EKF odom callback에서 최신 PF pose를 `/car_state/pose`로 발행한다. 따라서 EKF 출력이 끊기면 PF pose가 있더라도 제어용 pose 발행이 끊긴다. Gym과 speed_estimator는 노드 기본 시계의 create_timer를 사용한다. 시스템 시각 역행이 steady 제어기에 직접 들어가는 대신 이 공급 경로를 거쳐 영향을 줄 수 있다. 공식 소스/설치본은 읽기만 했다.

## 실측 연결

과거 direct 성공은 시각 오프셋 step 약-.69/-.92초 전후 IMU·EKF·PF·control_pose가 약1.63초 공백이었다. 첫 stop 시 recorder pose age508.7ms, 이후43개 stop에서 정상 명령으로 복귀했다. 같은 판 두 번째 정지도509.3ms/44개였다. 과거 zero 성공은 약1.58~1.59초 공백, pose age526.9ms/41개 stop이었다. 이 정지 표본의 callback은 .23~.36ms 수준이고 x 등 진단값이 초기 NaN으로 남아 있어 MPPI 계산 이전 반환과도 맞는다.

신규 성공 판에서도 역행 후 약.5초에 stop이 시작하고 입력이 돌아오면 재개한다. recorder의 pose receipt age는 제어기 내부 receipt age와 완전히 같지는 않지만 코드·정지/재개 형태·여러 판의 일치가 pose-stale 판정을 지지한다. 기록되지 않은 내부 callback timestamp를 실측했다고 주장하지 않는다.

|ID|stop 표본|정지 구간|관측 drive 후 clock step 수|전체수명 최대 step 절댓값 ms|관측 주행 control_pose 최대 공백 ms|
|---|---:|---:|---:|---:|---:|
|zr1207-s1-direct|11|1|2|796.2|786.2|
|zr1207-s1-zero|13|1|1|785.6|805.5|
|zr1207-s2-direct-r1|21|2|2|744.4|770.0|
|zr1207-s2-zero|0|0|0|745.4|344.2|
|zr1207-s3-direct|19|2|2|775.5|803.3|
|zr1207-s3-zero|11|1|1|767.8|794.1|

step은 연속 recorder 행의 `(ROS receipt - monotonic receipt)` 차가20ms 초과인 사건이다. 마지막 drive 뒤 정리 구간 step이 포함될 수 있는 “drive 후” 개수와 실제 주행 영향을 혼동하지 않는다. 모든 사건 상대시각은 new_audit.json에 있다. 신규 seed2 collision의354.6ms callback과345ms 공급 공백은 collision event 이후이므로 충돌 선행 지연으로 보고하지 않는다.

## 별도 70초 timer 실험

주행6판 종료 후, 같은 격리 컨테이너의 별도 ROS_DOMAIN_ID=75에서 실행했다. 센서/drive 발행 없이 같은 single executor에20ms default ROS timer와20ms STEADY_TIME timer를 설치했다. 시계 조작, preload, /clock, 가상시간, timestamp 덮어쓰기는 없었다.

- 역행: 시작23.397초에 -735.448ms, 55.873초에 -720.282ms.
- default ROS timer: 최대 간격 756.393ms, 100ms 초과 공백2회.
- steady timer: 최대 간격 31.093ms, 100ms 초과 공백0회.


[실험 코드](zero-relay-20261207/timer_probe.py), [실측 JSON](zero-relay-20261207/timer_probe.json). 이는 기본 timer가 시각 역행에 따라 멈출 수 있음을 직접 분리한 진단이다. Gym/EKF를 steady timer로 바꿔 주행했다는 뜻이 아니며, 그렇게 수정하면 평가 시간·적분에 영향을 줄 수 있어 이번 범위에서 적용하지 않았다.

## 호스트 읽기 전용 진단

- WSL `timedatectl`은 synchronized=yes, NTP active였다. timesync-status의 poll interval32s, offset 약-688.122ms가 관측됐다. 신규 주행 step 간격 약32초 및 크기 약-.7~-.8초와 유사하다.
- 커널은 Hyper-V TimeSync IC4.0, `hv_utils.timesync_implicit=1`을 보고했다. NTP와 WSL/Hyper-V 시간 공급의 상호작용은 유력 조사 후보지만 서비스별 settimeofday 추적 자료가 없어 특정 서비스를 원인으로 확정하지 않는다.
- Windows 이벤트에는 절전/재개가 있다. 지정 과거 p7 실행 구간(12/6 약23:14~23:18 KST)은23:03 재개 이후,23:26 절전 이전이었다. 해당 구간 절전 이벤트는 발견하지 못했다. 신규 시험도13:36 재개 이후 수행했다. 다른 시간대의 lid 이벤트만으로 이 실행 내 반복 역행을 절전 탓으로 단정하지 않는다.
- 동일 run CSV 안에서 monotonic은 증가하고 ROS receipt가 감소한 행이 존재하므로 단순 실행 재시작에 따른 시각 초기화가 아니다. header 역행만 있는 경우와 recorder ROS receipt 자체 역행을 별도로 집계했다. 서로 다른 run의 monotonic 원점을 이어 붙이지 않았다.

원시 host-events.json, timesync-status.txt, timesync-journal.txt는 `/home/user/adp-zero-relay-20261207/`에 비공개 보존했다. Windows/WSL 전체 설정, 시스템 시계 및 시간 동기화 서비스는 변경하지 않았다.

## 오차 집계와 한계

header-only 보간은 역행으로 같은 timestamp 영역이 겹치면 다른 시점 GT와 대응할 수 있다. 예를 들어 신규 seed1 zero 전체 PF 위치 RMSE .166m/max4.611m은 recorder monotonic 영역 변환 후 약.130m/max.273m이었다. 이것은 오프라인 집계 개선이며 실제 정지의 제거가 아니다.

[보정 JSON](zero-relay-20261207/new_errors.json)은 종류별 제외 수/총수/비율과 오차 유효 n, 충돌 전/전체 관측 주행 창을 분리한다. receipt-header lag가[-20,200]ms 밖인 표본은 모호하여 제외했다. GT bracket 실패도 결과 n에 반영되지만 clock 제외 수와 동일하지 않다. 메시지를 수정하거나 lag를 사후 최적화하지 않았다. 최초 관측 drive를 시간0으로 삼으므로 seed2 zero의 초기 약.666초 drive 기록 누락을 구별해야 한다.

## 조치와 잔여

이번 변경은 오프라인 감사 도구, 준비 실패 보고 수정, 결과 문서다. 호스트/센서/제어 시계 정책은 유지했다. 제어기의 stale 제한을 완화하거나 header를 now로 덮어 정지를 숨기지 않았다. 과거 실패한 clock shim/wrapper는 재적용하지 않았다.

다음은 호스트 담당자의 시간 동기화 공급자 확인 및 허가된 범위의 조치, 별도 timer 재진단, 같은 주행 기준 재시험 순서다. 시간 환경 개선 후에도 zero 가속 구간 PF 실패는 독립적으로 검증해야 한다. 팀장 승인 부재는 본시험만 보류하는 이유였고, 이번 독립7회 시도·분석·도구 검증은 실제 수행했다.

## 2026-12-08 최종 후속

시간 중지·원복 비교와 복구 지연 사실은 [시간 진단](final-followup-20261208/TIME_SYNC_DIAGNOSIS.md), 첫 drive 기록 개선 및 PF 원인 분리는 [PF 초기 가속 분석](final-followup-20261208/PF_INITIAL_ACCELERATION.md), 추가 실행 전체와 gate/A-05 상태는 [최종 현황](final-followup-20261208/FINAL_NOISE_STATUS.md)에 기록했다. 이 문서의 과거 결과는 유지한다.
