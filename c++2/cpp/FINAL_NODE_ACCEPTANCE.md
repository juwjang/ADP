# 최종 노드 인수 증거 — 2026-12-02

상태: B 구현/시험 보강 완료 범위와 공동 인수 차단 조건을 분리한다.
Berlin 폐루프 및 GT-free 승인은 이 문서로 부여하지 않는다.

## 기준과 범위

- 검증된 최종 B 구현 SHA: d7b6b392089c35095112b4904de2e6ab89ebc00f.
- 전달 HEAD는 이 구현에 인수 문서/요약 JSON만 추가한 후속 커밋이며 최종 채팅에 전체 SHA를 기록한다.

- B 시작: 3325577bc20257c2d57f977ed04bb8ed22474734.
- 고정 수치 A: 80ad37c9aa0b9e618c76e59eeefcb6db3750082c.
- Phase 1 OFF 기준: A f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029,
  B 1648c8bef7032cfe56c3152f4c86f2842333637b.
- 문서 참조: 2d2128336c411df48e9ea901ab290fffdfb6ed8d,
  7b7aca3ded08ab3d7af31287ead3c5d15cb18e7e,
  d032f76a2c308f5eddf8fbf236aadef2d489d73a.
- A 소스/MPPI/GroupPlanner 수치 알고리즘 변경 없음. A 브랜치 merge 없음.
- 운영 변경: ControlCore 내부 명시적 리셋, timestamp odom stale 정지,
  비정상 구성 초기 거부, 선택적 Profile/단계 trace,
  별도 상세 CSV와 report, 실행 중 ROS 파라미터 변경 거부.
- 시험 변경: strict_trace.py, node_parity.cpp/py, escape_edges.py,
  ControlCore 시험, 시험 전용 ROS H3/reset 바이너리, load/timing_summary 도구.

## P0 비교기

phase2_joint.py는 A strict.py에서 유래한 test/strict_trace.py를 호출한다.
유한 쌍에만 1e-12 + 1e-9*abs(reference)를 적용한다. ±inf는 같은 부호만,
현재 모든 필드에서 NaN 거부(OFF 비트 비교도 NaN 거부).
프레임 수/필드/shape/size/offset/파일 범위를 검사하고, 이산값과 memory side는 정확 비교한다.
OFF는 원소 비트와 전체 payload SHA256을 모두 비교한다.
32개 비유한 정책 조합, 허용오차 경계, signed zero, 손상 metadata 음성 대조 및
원래 finite-vs-inf false PASS 재현/거부 selftest를 통과했다.
B의 다른 Python 비교기는 np.testing.assert_allclose 또는 문자열 비유한 비교였으며
동일한 사용자 정의 허용식 결함은 발견하지 않았다.
보존 /tmp/adp-phase2-joint의 12개 시나리오/모드를 재검사해 모두 통과했다.
A 공식 Step 4 결과를 이번 실행으로 재표기하지 않는다.

## P1 원본 Python 연속 노드 차등

B.NodeParity는 ROS overlay에서 실제 c++2/python_reference/mppi_racer/node.py의
MPPIRacer 생성자 및 waypoint/pose/odom/raw/tracked/control callback을 실행한다.
C++ runner는 실제 ControlCore에 동일 MPPIResult를 주입한다. 실제 MPPI 최적화 성능 시험과 구분한다.
20인스턴스, 총 1,520 callback. Python의 계산을 다시 구현하지 않는다.
Python sys.settrace로 원본 함수의 실제 지역변수를 읽어 다음을 비교한다:
LPF/clip 뒤 steer, 기본 speed, cond_decel 뒤, visibility 뒤, unstick 뒤, start cap 뒤.
MPPI에 전달된 예측 state/steer_now/shift/병합 장애물, 최종 wire float32 명령,
observer 상태 및 raw candidate n을 함께 비교한다.

18개 70콜백: jitter(.025/.018/.04/.027), delay 0/.03, LPF .4,
lookahead 0/1/2 및 저속 보완, profile mode 0/1/2, static tracked/raw 병합,
forced stop, visibility 랩 경계, unstick/start cap, 중복 끝점 제거,
12번째 callback의 속도 waypoint 갱신과 raw generation, 실제 .5초를 넘는 stale pose.
추가 2개 130콜백: 지속 shield/정지, 실제 escape 활성화 단언 및 해제.
H1의 geometry/planner/group 주소와 그룹 기억 보존은 기존 ControlCore 단위 시험에서 유지한다.

정상 double 비교는 지정 허용식, 이산 상태 및 float32 wire 명령은 정확 비교한다.
이 runner의 observer는 Python 원래 double 반영 정책에 맞춰 비교한다.
운영 C++의 wire float32 재반영 정책은 그대로이며 H3/reset ROS 시험에서 실제 발행 후 목표를 검증한다.
비영 조향의 장기 float32 observer 차이를 전부 동일하다고 주장하지 않는다.
초기 준비 누락은 기존 코어 시험과 실제 ROS 첫 입력 이전 미발행 단언을 조합해 검증한다.

## P2 실제 ROS 실패/센서 정지

기존 15조합에 같은 rank의 잘못된 extent를 추가한 코어 matrix는 18조합이다.
생산 A의 validation에서 예외가 발생한다. buffer 오류를 B에서 중복 검증하지 않는다.
ADP_ACCEPTANCE_TESTS=ON일 때만 mppi_racer_fault_test 실행 파일을 추가 빌드한다.
일반 mppi_racer_cpp에는 test_* 파라미터 및 주입 코드가 없다.

실제 /drive subscriber 검증:
PP stage 0: calls=20/hits=1, 후보 stage 1: 23/1, 최종 stage 2: 24/1.
오류 후 관측을 계속 보내면서 41개의 후속 0/0 메시지, 호출 수 고정,
observer target=0, creep/unstick에 의한 정지 해제 없음을 확인했다.
정상 +inf TTC 및 비유한 steer/accel/speed는 기존 코어 시험에서 유지한다.
실제 ROS는 최초 필수 입력 이전 미발행, pose만 계속 보낼 때 odom stale 정지,
odom만 계속 보낼 때 pose stale 정지, fresh 입력 복구도 검사한다.

odom timestamp를 제공하는 호출(ROS)은 state_timeout을 넘으면 비래치 정지한다.
이는 Python의 기존 pose-only stale 방어에 추가한 정책이다.
기존 timestamp 없는 단위 호출 API는 유지한다. 관측 수신 중단을 자동으로 정상 빈 관측으로 바꾸지 않는다.

## P3 설정/escape 경계

B.EscapeAdditionalEdges: 228콜백. stationary_s_max, ahead_min, corridor_min,
wall_min, pred_gap_min, speed/speed_min, predict_s 주변 nextafter 설정과
NaN/+inf/-inf accel/TTC 진입·해제 전환을 원본 Python과 비교했다.
기존 3,600콜백, 동결 82콜백, 21개 임계 시퀀스, predicted_wall 저속 재시도는 유지한다.
설정값 주변 시험이 모든 실제 계산 분기의 정확한 등호 도달을 입증하는 것은 아니다.
특히 pred_gap/predict_s의 모든 기하 임계면을 완전히 열거한 인수는 남아 있다.

control_rate/dt/horizon/samples/gains/속도·조향 범위 및 비유한 핵심 설정을 초기 거부한다.
Python/A의 speed_step=0 및 음수 인덱스는 보존하고 정규화 후 배열 범위만 검사한다.
A의 squeeze validation을 재사용한다. 비유한 grp_pair_w/visibility 값도 거부한다.
모든 파라미터 조합/극단 메모리 크기/모든 malformed DTO를 검증했다고 주장하지 않는다.
ROS 파라미터는 생성 후 immutable: dt/horizon 변경 요청은 실패하며 캐시와 rollout이 달라지지 않는다.
시험 전용 바이너리의 test_*만 예외다. 운영 변경은 재시작으로 적용한다.

## P4 내부 리셋 계약 (운영 서비스 미합의)

ControlCore::reset_explicit(now)는 내부 인수 API다. 자동 재출발 없음.
성공 전제: fault latch, 형상 fault 아님, 유효 track/pose,
최근 pose/odom/tracked heartbeat와 실제 0 속도 발행 확인,
유한 pose/odom/관측, abs(odom)<=.1. 시간은 미래가 아니고 state_timeout 이내여야 한다.
raw_obstacles 활성 상태는 raw 유효성/재수신 계약이 없으므로 거부한다.
이는 팀 확정 운영 재출발 계약이 아니며 보수적인 내부 시험 범위다.

새 ControlCore/Track/GroupPlanner/공개 make_planner 및 bind를 모두 준비한 후
noexcept commit한다. 이전 planner→group→track 수명 순서를 지킨다.
실패 시 이전 객체/주소/generation/fault를 보존한다.
성공 시 warm start/prev_u/A측면기억/B그룹기억/RNG(seed 재시작)/raw 후보/
shift/이전 명령/observer/escape/시간 누계를 초기화하고 generation을 1 증가시킨다.
유효 waypoint 형상·속도와 fresh pose/odom/tracked 관측은 새 객체에 전달한다.
형상 변경 fault는 기존 track으로 해제하지 않는다.

코어 시험: moving/누락/stale/미발행 거부, factory 실패 시 원자성,
성공 후 새 planner/빈 기억/다음 정상 control, 형상 fault 거부.
시험 전용 ROS reset은 요청을 처리한 callback에서 0/0만 발행하고
다음 callback부터 제어한다. 실제 subscriber의 후속 양의 명령과 성공 응답 확인.
운영 서비스 이름·권한·raw/TF 유효성 계약이 확정되기 전 일반 노드에 노출하지 않는다.

## P5 로그/계측

기존 log_path/profile_path CSV 의미는 유지한다.
- detail_log_path: t,x,y,yaw,v,s,d,steer,accel,speed_cmd,step_ms,min_ttc,shield,n_obs.
  step_ms는 이번 상세 파일에서 실제 MPPI 호출 구간이며 Python의 전체 제어 계산 시간과 구분한다.
- timing_path: callback ID, steady ns 진입/MPPI 시작·종료/후처리 완료/
  publish 호출·반환/pre_timing_write/종료, published/status,
  waypoint/pose/odom/tracked/raw sequence·수신·준비·age, A Profile 7단계 ms.
- report_enabled: 2초 단위 평균/p50/p95/p99/max/>25ms, 속도/TTC/shield/관측 수 보고.

미발행 callback도 timing CSV에 포함한다. publish 시각=0과 status=not_ready로 구분한다.
종료 시각은 행 구성 뒤 callback의 마지막 계측 지점이다. 행의 파일 쓰기는 다음 callback 진입 뒤
수행하여 그 callback 비용에 포함한다. 마지막 pending 행은 정상 종료 시 flush한다.
강제 종료 시 마지막 행 소실 가능성을 기록해야 한다. 계측 함수 반환/스케줄러 overhead 자체까지 측정한 것은 아니다.
ROS header 시간과 steady 시간을 빼지 않는다. 수신 시각은 B subscription callback 진입이며
센서 취득 시각/DDS ready 시각이 아니다. input ingress→publish는 마지막 수신 callback 표본 기준이다. 실제 accepted/consumed 버전은 기록하지 않으므로 소비 입력 age를 증명하지 않는다. (2026-12-02 코드 감사 정정)
외부 subscriber의 end-to-end 지연은 측정하지 않았다.

timing_summary.py는 초기화/첫 100 발행 warmup/steady/전체/normal/stopped를 분리하고
모든 시도·미발행 사유, publish Hz=(N-1)/기간, nearest-rank 분위수,
25ms 초과수·비율·최장 연속, 입력 age와 ingress→publish를 낸다.
A 단계 profile과 전체 step은 중첩이므로 합산하지 않는다.
raw callback의 received→ready는 전체 raw 처리 범위다. prediction/group 전용 독립 span은 아직 없다.
상세 주행 CSV의 관측 수와 timing은 별도 파일이며 모든 상태의 n_obs를 timing 행에 직접 넣지는 않았다.
계측 OFF는 추가 Profile·진단 투영·단계 map·파일 I/O를 피한다.
실제 코어 40콜백에서 trace ON/OFF 명령 동일성 시험 통과.

## 재현

기존 컨테이너 /work=B, /work/.refs/a-phase2=고정 A. A 참조 소스 수정 없음.
GCC9.5/CMake3.22.1/C++17, Release -O3 및 -fno-fast-math -ffp-contract=off.

```bash
# 컨테이너 내부, 기존 빌드 설정은 PHASE2_GROUP_HANDOFF.md 참조
cmake --build /tmp/adp-phase2-release -j4
ctest --test-dir /tmp/adp-phase2-release --output-on-failure
ctest --test-dir /tmp/adp-phase2-release -R '^B[.]' -V
python3 -B /work/c++2/cpp/test/strict_trace.py /tmp/adp-phase2-joint /tmp/strict-new-output.json
bash /work/c++2/cpp/test/build_acceptance_ros.sh
bash /work/c++2/cpp/test/run_load.sh
```

ROS overlay: /opt/ros/humble, /home/misys/f1tenth_ws/install,
/home/misys/forza_ws/race_stack/install, /tmp/adp-acceptance-ros-install.
실행 바이너리: /tmp/adp-acceptance-ros-install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp.
load.py는 이 절대 경로를 직접 실행해 ros2 wrapper PID와 RSS를 혼동하지 않는다.
A 7b7aca3의 step5-prep/configs/p2_y.yaml을 /tmp/adp-load-y.yaml로 준비해야 한다.
수치 trace 원본은 /tmp/adp-phase2-joint에 필요하며 clone만으로 외부 자료까지 재현된다고 주장하지 않는다.

## GT-free/TF 인수 및 Berlin 진입 차단

B가 확인한 실제 ObstacleArray 필드는 header, obstacles뿐이다. TF 실패/유효성 비트가 없다.
정상 빈 관측과 TF 실패 후 identity 변환을 B가 안전하게 구분할 수 없다.
외부 담당자 인수 증거 없이는 GT-free/관측 신뢰성 완료로 보고하지 않는다.

| 담당 | 필요한 실제 증거 |
|---|---|
| 상태 추정 | 허용 odom/IMU 공급자, message type/QoS/covariance, 차체축·단위·부호, time source/use_sim_time, 노이즈/seed, EKF 실제 입력 마스크/출력, PF motion update 경로 |
| Perception | scan frame과 stamp의 실제 TF authority, 추정 pose만 사용한 map 변환, 최신 TF fallback/소실 동작, 유효성·heartbeat 계약, static extrinsic과 0.27m 보정 중복 없음 |
| 평가/팀 | 지도 지문, 초기 pose/PF 수렴, 단일 /drive, GT 채점 전용 격리, 시작 전 PF/GT 확인 프로세스 종료, 요청/실제 배치 미달 채점 |
| B/공동 | raw 활성 reset 계약, 비영 float32 observer 장기 차이, 잔여 기하 escape 경계, 모든 입력 실패 상태의 최종 인수 서명 |

B 입력 QoS는 depth10 reliable/volatile, pose/odom/waypoint/raw/tracked 표준 토픽을 유지한다.
frame/좌표계 검증은 공급자 계약에 의존하며 B가 외부 추정/인식 코드를 수정하지 않았다.
A 감사의 odom_GT→EKF/PF 경로와 Gym TF→detect 경로는 해결 증거를 받지 못했다.

Berlin 기하 검증 488점/48.783921070650806m는 A의 완료 결과를 참조한다. 폐루프 결과가 아니다.
BASE/OFF/Y는 A 도구를 재사용하고 Y의 grp_cl_w=50을 C의 300/cl_thr=.20과 혼동하지 않는다.
요청5/실제4 사례(2026 lap2/4,2030 lap1,2031 lap6/9)를 삭제·재분류하지 않는다.
실제 배치/관측 수 및 후보 ID/순서를 별도 기록하고 미도달/초기화 실패도 분모에 남긴다.
예비 3회 및 후속 36+36 계획은 팀 승인 뒤에만 실행한다. 이번 Berlin 주행 0회.


## 최종 실행 결과 및 성능 판정

| 항목 | 실제 결과 |
|---|---|
| 전체 Release | 191/191, 실패/skip 0, 82.36s (A178+B13) |
| 변경 범위 ASan/UBSan | 4/4, 9.05s |
| 원본 Python | 120 passed, 35.45s |
| 노드 연속 차등 | 1,520 callback 통과, 실제 escape 활성화 단언 포함 |
| 추가 escape | 228 callback 통과 |
| 강화 비교기 | selftest 및 기존 trace 12쌍 통과 |
| 실제 ROS | OFF 216/Y 214 메시지, H3 3단계 및 시험 전용 reset 통과 |
| 실제 파라미터 | 최종 실행 파일의 서비스에서 138개 조회, K1024/T30/40Hz/Y 값 확인 |
| warm history reset 추가 | 전체 회귀 후 Release 및 sanitizer B.ControlCore 별도 재실행 통과 |

추가 warm reset 시험은 실제 A/B를 20콜백 실행해 기억과 RNG/warm start를 만든 뒤
fault→reset을 수행하고 같은 seed의 새 코어와 다음 5콜백 명령/그룹 기억을 정확 비교한다.
최종 전체 CTest 등록 수는 내부 GTest 추가로 증가하지 않는다.
이전 188/188이나 A Step4의 별도 실행을 신규 결과로 사용하지 않았다.

부하 설정은 A 7b7aca3의 p2_y.yaml, K1024/T30/40Hz/seed2026/ST substeps2이다.
실제 운영 RNG를 유지하고 noise를 주입하지 않았다. 동일 원형 합성 waypoint와 고정 pose/odom,
raw/tracked 메시지를 사용했으며 폐루프나 Berlin 주행 성능이 아니다.
조건별로 새 프로세스, 장애물 0/1/3/5, 정상 입력 구간 60/60/90/150초 후
속도 갱신·센서 stale 구간을 포함했다. 네 조건을 직렬로 실행하고 자체 빌드/회귀와 겹치지 않았다.
호스트 전체를 실시간 전용으로 격리한 시험은 아니다.

아래 steady는 첫 100개 발행 이후이며 정지 구간도 버리지 않는다. 별도 normal/stopped,
전체/초기화/warmup, 입력 age, ingress→publish 결과는 작은 JSON에 있다.
발행률 및 지연은 publisher 측이며 subscriber end-to-end 지연이 아니다.

| 장애물 | 전체 시도 / 발행 | steady publish p99 / max(ms) | >25ms / steady 발행 | steady Hz | peak RSS(KiB) |
|---:|---:|---:|---:|---:|---:|
| 0 | 2573 / 2536 | 24.131 / 52.308 | 21 / 2436 | 40.011 | 29904 |
| 1 | 2509 / 2472 | 47.713 / 109.105 | 249 / 2372 | 38.978 | 31596 |
| 3 | 2855 / 2817 | 44.092 / 63.244 | 2696 / 2717 | 30.202 | 34652 |
| 5 | 3394 / 3356 | 62.496 / 93.957 | 3245 / 3256 | 21.888 | 37384 |

**40Hz/25ms 성능 인수는 FAIL/미충족이다.** 특히 3/5 장애물에서 마감 초과가 빈번하다.
실측 없이 최적화를 추가하지 않았으며, 이번 작업에서는 수치 알고리즘 최적화를 수행하지 않았다.
최초 3개/60초 시험은 1,896회 발행(31.608Hz)으로 2,000회 요구에 실패했다.
이 실패 CSV/로그를 보존하고 longer-duration 재시험과 분리했다. 기대값 완화나 실패 삭제 없음.
peak RSS는 직접 실행한 노드 PID의 종료 직전 /proc/status VmHWM이다.

[상세 요약/증거 지문](test/acceptance_results.json) · [실제 파라미터 dump](test/acceptance_parameters.json)
파라미터 snapshot은 같은 바이너리·Y 설정의 별도 격리 domain72 실행이다.
파일 경로 파라미터는 부하 조건별 출력 경로와 snapshot 경로가 다르다.
수치 적용값은 같으며 dump 파일 자체의 지문을 기록했다.

운영 바이너리 SHA256: `99e0fa012bd266c9f7bbbc9fe2e15023381d3a65ac21c3cedebb1ed27a3a28da`.

파라미터 dump SHA256: `0775664e279dcd27b56e1b4afbfe1cb3816ef49c766da08d769cd36add492050`.

최종 기록: /tmp/adp-final-all.log, adp-final-san.log, adp-final-ros.log,
adp-final-parameters.json, adp-warm-reset.log, adp-warm-reset-san.log,
adp-load-final-{0,1,3,5}.csv 및 각 summary.json/log.
이전 실패: /tmp/adp-load-3.csv 및 adp-load-3-failed-summary.json.
대용량 CSV는 Git에 포함하지 않았다. 컨테이너 재시작 후에도 보존되지만 삭제 시 재생성해야 한다.

## 최종 인수 상태

- 완료: P0 비교기, sampled 정상/escape 노드 연속·중간값 차등, 실제 ROS H3/latch,
  timestamp odom/pose stale, 내부 reset 및 실패 원자성/새 seed 동등성,
  주요 설정 경계, A Profile/별도 상세 CSV/report/발행 지연 계측,
  최종 Release/sanitizer/ROS 및 운영 RNG 직렬 합성 부하 측정.
- 부분 완료: 모든 비영 float32 observer 장기 상태 차이, 모든 escape 기하 임계면,
  극단 크기와 모든 설정 조합, prediction/group 독립 span, timing 각 행의 관측 수 직접 연결.
  report의 비계산 stale 행 기본 진단값은 주행 샘플과 구분해 해석해야 한다.
- 공동 합의 필요: raw/TF 무효 관측 계약, raw-enabled reset/운영 서비스 권한,
  허용 센서·TF authority·노이즈/seed·지도/초기화·배치 미달 채점.
- 성능 인수 미충족: 현 환경의 3/5 장애물 40Hz/25ms. 원시 결과를 보존했으며 후속 원인 분석 필요.
- 미실행: GT-free 실제 센서/TF 연결 입증, Berlin 폐루프 평가 및 전체 평가 매트릭스.

따라서 팀에 전달할 코드는 확보했지만 **최종 노드 안전성 및 Berlin 평가 착수 승인은 보류**한다.
A/팀장은 위 실제 차단 조건과 보존 지문을 기준으로 다음 공동 인수 범위를 결정해야 한다.
