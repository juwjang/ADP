# Phase 1 공개 API / ROS node 통합 체크포인트

상태: 공개 API 이관과 ROS 실행 가능한 초기 통합 구현.
전체 노드 동등성·실패 주입 인수시험은 미완료. 최종 운영 승인 상태가 아니다.

## 기준
B 시작: d26fee1aea649cf300d3ea3034b80c713c9ddf15.
A 현재: 68f406fee5d3af1c58331eac478a28b75a503b22.
이전 A: a6ca78df11a0ec4e0d7bb3d8e10c5210c998b7a7.
기존 /tmp/adp-b-release는 보존하고 /tmp/adp-b-public-release를 새로 사용했다.
A detached .refs/a를 깨끗한 상태 확인 후 신규 커밋으로 이동했다.
이전 A는 해당 커밋으로 별도 worktree 생성하여 재현 가능하다.

## 공개 API
group_evaluator.hpp → mppi_racer/group_field.hpp.
escape_track.hpp → mppi_racer/track_geometry.hpp.
두 adapter INTERFACE에서 A/src 제거.
actual_step / actual_continuous 시험 타깃만 A/src 및 A/test를 PRIVATE 사용.
B control_core는 runtime.hpp와 공개 API로만 make_planner/bind/step,
current_idx/speed_profile/prepare_speed_profile/apply_speed_profile를 호출한다.
A 소스 복제·변경·merge 없음. 모든 기존 시험 보존.

## 소유권 및 정책
ControlCore 멤버 선언순서 TrackGeometry → GroupPlanner → PlannerRuntime.
역순 파괴로 planner가 먼저 소멸한다. 객체를 heap에 고정해 주소를 유지한다.
raw와 projector는 같은 Track DTO/geometry를 참조한다.
rclcpp SingleThreadedExecutor로 callback을 직렬화한다.

waypoint 최소 4개, 배열 길이/finite 검사, 닫힌 끝점 1e-3 미만이면 제거.
기존 좌표/폭/순서의 정확한 일치 확인 후 속도만 갱신한다.
속도 반복 판단은 np.allclose 기본 atol=1e-8, rtol=1e-5와 같다.
prepare → apply 성공 후에만 generation 증가.
Track/DTO/group/planner/bind 유지, hint 무효화 후 다음 제어에서 재투영.
raw는 즉시 초기화하지 않고 다음 raw callback에서 generation 차이로 재생성,
그 프레임을 정확히 한 번 처리한다.

형상 변경은 기존 유효 경로를 보존하고 fault latch로 정지하는 방어 정책이다.
이 정책의 실제 운영 승인은 별도 공동 확인 대상이다.
step 예외/nonfinite command 발생 시 같은 callback 재시도 없음.
fault latch 이후 매 callback 0/0 명령, unstick/creep 후처리 우회.
자동 복구 정책은 합의 확인 자료가 없어 구현/활성화하지 않았다.
정상 +inf min_ttc를 일괄 오류로 판정하지 않는다.
stale pose는 0/0 발행하며 fault latch와 구분한다.
최종 ROS float32에 저장된 실제 명령을 publish 후 observer/release에 반영한다.

## ROS 패키지
위치 c++2/ros/adp_mppi_racer
package adp_mppi_racer / executable mppi_racer_cpp / node mppi_racer_cpp
입력:
- /global_waypoints_scaled : f110_msgs/WpntArray
- /car_state/pose : geometry_msgs/PoseStamped
- /car_state/odom : nav_msgs/Odometry
- /perception/obstacles : f110_msgs/ObstacleArray
- /perception/detection/raw_obstacles : 동일 타입, 옵션 활성시에만 구독
출력 /drive : ackermann_msgs/AckermannDriveStamped
depth 10, 기본 reliable/volatile QoS, frame_id base_link, ROS clock stamp.
is_static이면 vs/vd=0, 나머지 속도 유지. d_right→d_lo, d_left→d_hi.

실제 설치 C++ header 및 Python Wpnt의 vx_mps/d_left/d_right를 확인했다.
ros2 interface show가 처음 다른 메시지 정의를 출력했으므로 원본/설치 헤더/
Python get_fields_and_field_types까지 대조했다. 실제 메시지 교환 smoke 통과.

## 파라미터 및 후처리
src/mppi_parameters.inc에 A MPPIParams 83개 실제 타입/기본값을 선언했다.
Python 추가 제어 파라미터는 NodeConfig 및 ROS node.cpp에 대응.
escape 설정은 옵션 OFF에서도 선언하므로 YAML에서 미리 설정 가능하다.
visibility CSV, log_path, profile_path 읽기/열기 실패는 시작 오류로 처리한다.
phase1.yaml은 기본 OFF 설정 예시이며 launch는 기본 파라미터로 시작한다.
개별 YAML 적용: ros2 run ... --ros-args --params-file PATH.

prepare/observer → predict_state → step → steering LPF/clip →
shield_command/forced-stop/escape 또는 speed_command/lookahead/profile →
cond_decel → visibility cap → unstick → start cap → observe → publish.
음수 odom은 제어 state에서 0으로 제한한다.
raw update는 센서 callback에서만 수행한다.
Python 대비 의도적 차이:
- 잘못된 형상 변경과 제어 오류는 latch 정지.
- 로그 CSV는 t/steer/speed/stop/callback_ms, profile CSV는 t/callback_ms만 기록.
  Python의 단계별 profile/log 컬럼과 2초 report_cb는 아직 동일하게 이식하지 않았다.
- ROS 메시지 float32 반올림 결과를 observer에 재반영.
- 모든 파라미터의 비정상 조합에 대한 완전한 validation은 아직 아님.

## 재현
WSL에서 기존 컨테이너를 사용한다. 빌드/로그는 컨테이너 /tmp.

    docker exec adp-cpp2-dev bash

컨테이너 내부:

    source /opt/ros/humble/setup.bash
    source /home/misys/f1tenth_ws/install/setup.bash
    source /home/misys/forza_ws/race_stack/install/setup.bash
    cd /tmp
    colcon --log-base /tmp/adp-ros-log build --base-paths /work/c++2/ros/adp_mppi_racer --build-base /tmp/adp-ros-build --install-base /tmp/adp-ros-install --cmake-args -DADP_A_SOURCE=/a/c++1/cpp -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
    source /tmp/adp-ros-install/setup.bash
    ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python3 -B /work/c++2/ros/adp_mppi_racer/test/smoke.py

smoke는 고립 domain에서 합성 원형 경로를 사용한다. Berlin 주행 시험이 아니다.
실제 운용에서는 Python controller와 이 node를 동시에 실행하지 않는다.
순수 수치 시험은 별도 BUILD_TESTING=ON 빌드에서 수행한다.

## 검증된 항목
- 최신 A 173개 포함, B 추가 총 182 CTest 등록.
- 최초 공개 이관 181/181 통과.
- 제어 코어 추가 후 전체 182/182 통과 (82.55s).
- 이후 H1 직접 그룹 기억 검사 보강: B.ControlCore 별도 통과.
- H1: geometry/DTO/planner/group 주소와 실제 그룹 기억 유지,
  속도 2.0 반영, idx 무효화/재투영, generation 증가,
  raw 지연 초기화/프레임 1회, 실패 갱신 generation 유지, 형상 변경 latch.
- 준비 안 됨/음수 odom/stale pose/nonfinite state/fault 다음 callback 정지 시험.
- 동결 continuous raw 30콜백: 후보 전체 상태, confirmed, merged 직접 비교 통과.
- escape 기존 3600+동결82 유지, 21개 threshold 시퀀스 추가.
  TTC .08/.5, accel 1, v .1/.3, 시간 0.15/2.0 주변 비교.
- predicted_wall에서 실제 낮은 creep 속도 재시도 fixture 통과.
- ROS colcon 실제 빌드 성공. 실제 메시지 정상 명령, publisher 1개,
  raw 구독, 속도 갱신 연속성, pose 중단 정지, 정상 종료 smoke 통과.
- 이전 test_node_publish skip은 PYTHONPATH=.로 overlay를 덮어쓴 원인.
  PYTHONPATH=.:$PYTHONPATH로 보존하면 실제 시험 1 passed.

## 아직 완료되지 않은 필수 검증
1. Python node와 동일 MPPIResult를 주입한 전체 후처리/clock 차등 시험.
2. H3 모든 malformed shape/짧은 버퍼/scalar zero/two 조합의 node 경계 주입 확대.
   현재 실제 A의 PP/후보/최종 단계 긴 버퍼 주입은 코어 정지까지 통과.
3. 자동 복구 후보의 상태 초기화 시험 (운영 자동 복구는 승인 전 비활성).
4. 모든 escape 임계값·NaN/inf 및 모든 파라미터 조합의 전용 경계 시험.
5. Python과 동일한 세부 로그·profile/report 기능.
6. 운영 K=1024/T=30 수천 callback, 실제 센서 부하/장시간 성능.
7. Berlin 0/1/3/5 장애물 주행.
필수 node 안전성 인수시험 미완료이므로 Berlin은 진행하지 않았다.
자동 복구·형상 교체는 공동 합의 대상. Phase 2 착수/운영 승인 상태 아님.

## 체크포인트
/work는 B, /a는 A read-only. 기존 컨테이너/타 팀 브랜치 변경 없음.
실행 로그:
 /tmp/adp-public-final-tests.log
 /tmp/adp-public-san-tests.log
 /tmp/adp-public-python.log
 /tmp/adp-ros-build.log
 /tmp/adp-ros-smoke-node.log
 /tmp/adp-ros-callback.csv

## 추가 최종 결과
- 실제 A PP/후보/최종 evaluator에 긴 buffer 주입:
  callback 예외를 latch 정지로 변환하고 다음 callback 재호출 없음 확인.
  PP 최초 시험은 pp_fraction=0으로 경로가 실행되지 않아 실패했다.
  시험 설정만 .25로 변경하여 세 경로 모두 주입됨을 확인했다.
- 테스트 planner로 steer NaN, accel inf, speed NaN, step 예외 주입 통과.
  정상 +inf TTC는 출력 허용. 운영 planner는 공개 make_planner만 사용한다.
- ROS 환경 보존 후 Python 전체 120 passed, 0 skipped (89.68s).
- ASan/UBSan raw+escape+control 3 CTest 모두 통과 (68.44s).
- 최종 ROS smoke 163 메시지. K=64/T=10, seed=0, SingleThreadedExecutor,
  합성 원형 경로, 장애물 0, profile CSV ON, stale 정지 구간 포함.
  callback 평균 0.2310 ms, p50 0.2188, p95 0.3923, p99 0.5089,
  최대 0.5378, 25ms 초과 0/163.
  워밍업 제외/수천회/실제 PF/운영 K=1024 조건이 아니므로 운영 성능 판정 불가.
- node 전체 Python 차등, 완전한 escape 경계, 세부 profile/report 및
  Berlin 주행은 여전히 미완료. 이 구현은 후속 인수시험용이다.

최종 변경 상태에서 전체 Release 182/182 통과 (48.84s, 실패/skip 0).
최신 H1 및 H3/nonfinite 주입을 포함한 B.ControlCore도 Debug ASan/UBSan 재실행 통과.
