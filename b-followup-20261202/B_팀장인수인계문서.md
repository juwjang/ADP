# 팀장 인수인계 · B 운영 설치와 시험 의존성

2026-12-02 · 담당 B 주성호 · 팀 공유용. 운영 승인 문서가 아니다.

## 기준 커밋과 읽는 순서

| 구분 | 전체 SHA |
|---|---|
| B 증거/작업 시작 HEAD | `b662e6aa7ca569311388c9d61fcc57b6f575638a` |
| 검증된 B 구현 | `d7b6b392089c35095112b4904de2e6ab89ebc00f` |
| 고정 수치 A | `80ad37c9aa0b9e618c76e59eeefcb6db3750082c` |
| A 신규 문서·분석기 | `2f56002ca53ffd423a754b405f1e8f0d9cef8fc3` |

이번 변경은 문서와 보존 CSV 재분석뿐이다. 운영 코드·수치 엔진·파라미터는 변경하지 않았다.
새 회귀/부하/주행을 실행한 것으로 과거 시험을 재표기하지 않는다.
새 문서 사이 링크는 `주성호` 브랜치, 기존 소스·증거 링크는 위 전체 SHA로 고정했다.
문서 전달 커밋은 GitHub 파일 History 및 전달 메시지에서 확인한다.

[공통 인계](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/HANDOFF.md) · [안전성](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/SAFETY_ACCEPTANCE.md) · [성능](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/PERFORMANCE_REPORT.md) · [A/B 계측](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/TIMING_INTEGRATION.md) · [설치](https://github.com/juwjang/ADP/blob/주성호/b-followup-20261202/BUILD_DEPENDENCIES.md)

## 1. 설치 담당자에게 필요한 결론

운영 패키지는 `adp_mppi_racer`, 실행 파일/노드 이름은 `mppi_racer_cpp`다. A는 별도 고정 checkout의 `c++1/cpp`를 `ADP_A_SOURCE`에 지정한다. B 브랜치에 A를 merge하지 않는다. 새 컨테이너에서 `install_final_demo.sh`를 처음부터 실행한 검증은 **미실행**이다. 아래 명령은 기존 CMake/overlay에 맞춘 재현 절차이며 이번 회차에는 rebuild하지 않았다.

## 2. 운영 및 시험 의존성

| 구분 | 필요 의존성 | 확인 수준 |
|---|---|---|
| 운영 C++ | C++17 compiler, CMake≥3.22, Eigen3≥3.4, make/build-essential | B 기존 GCC9.5.0/CMake3.22.1, A CMake 요구 확인 |
| 운영 ROS | ROS Humble, ament_cmake, rclcpp, geometry_msgs, nav_msgs, ackermann_msgs, f110_msgs, colcon | 기존 overlay에서 실제 빌드·메시지 교환 성공 |
| launch | launch/launch_ros, 패키지 launch/config | cpp.launch.py는 기본값만 실행; params_file launch 인자 없음 |
| 수치 시험 | GTest, nlohmann_json, Python3, NumPy/SciPy/Numba/pytest, A/B 참조 소스·vectors | BUILD_TESTING=ON 때 필요, 운영 수치 스택 의존과 구분 |
| 노드/ROS 시험 | rclpy, 실제 f110_msgs·ackermann_msgs Python binding, PyYAML | overlay 유지한 Python 원본 노드 실행 필요 |
| 이번 CSV 분석 | Python3 표준 라이브러리 | 신규 apt/pip 의존 없음 |

A의 패키지 버전 표는 A 환경 자료다. B가 모든 apt 패키지의 깨끗한 이미지 설치 출처까지 재검증한 것은 아니다. f110_msgs는 프로젝트 workspace 제공 패키지로 pip 설치 대체가 아니다. 실제 메시지 필드가 기존 설치와 맞는지 확인해야 한다.

현재 B 컨테이너: `adp-cpp2-dev`, 이미지 tag `misys:forza_full`, 이미지 ID `sha256:e59f36ceb44b61eb8ca81d164a518b5466ffbfb43c8290ac0679c870a36520cc`, Ubuntu22.04.4. 호스트 WSL 배포판 Ubuntu24.04와 구분한다.

## 3. 고정 소스 준비 및 운영 빌드

GitHub 원격 접근 권한이 있는 환경에서 다음처럼 서로 다른 checkout을 만든다. 아래 B SHA는 실제 검증 구현을 포함한 증거 커밋이다. 문서만 추가된 전달 HEAD를 대신 사용할 수도 있다.

```bash
git clone --branch 주성호 https://github.com/juwjang/ADP.git ADP-B
cd ADP-B
git checkout --detach b662e6aa7ca569311388c9d61fcc57b6f575638a
git worktree add --detach ../ADP-A 80ad37c9aa0b9e618c76e59eeefcb6db3750082c
# 이후 경로는 컨테이너 안에서 접근 가능한 절대 경로로 설정한다.
B=$(pwd)
A=$(cd ../ADP-A && pwd)
OUT=$(mktemp -d /tmp/adp-b-production-XXXXXX)
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base "$OUT/log" build   --base-paths "$B/c++2/ros/adp_mppi_racer"   --packages-select adp_mppi_racer   --build-base "$OUT/build" --install-base "$OUT/install"   --cmake-args -DADP_A_SOURCE="$A/c++1/cpp"   -DBUILD_TESTING=OFF -DADP_ACCEPTANCE_TESTS=OFF   -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17
source "$OUT/install/setup.bash"
ros2 pkg prefix adp_mppi_racer
ros2 pkg executables adp_mppi_racer
sha256sum "$OUT/install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp"
```

overlay 순서는 Humble→f1tenth_ws→race_stack→B install이다. 다른 PC의 workspace 경로는 실제 설치 위치에 맞춘다. 이 경로는 실행 환경 입력이며 문서 탐색 링크는 GitHub를 사용한다. 각 `ros2 pkg prefix`로 실제 선택된 message package를 확인한다.

CMake Release cache는 `-O3 -DNDEBUG`, A/B 타깃에는 `-fno-fast-math -ffp-contract=off`가 추가된다. 새 빌드의 compile_commands/verbose 출력으로 확인한다. 이미지·compiler·link/build 경로가 다르면 바이너리 해시가 같다고 가정하지 않는다.

## 4. 실행·YAML·조회

단일 /drive publisher가 확보된 평가 승인 환경에서만 운영 controller를 기동한다. Python controller를 포함한 기존 controller launch를 먼저 확인하고 중복 실행하지 않는다. 이 문서는 지금 Berlin 주행을 시작하라는 지시가 아니다.

```bash
# 기본 launch: YAML 인자를 자동 수용하지 않음
ros2 launch adp_mppi_racer cpp.launch.py
# 위 프로세스를 종료한 뒤, 원하는 YAML로 직접 실행
ros2 run adp_mppi_racer mppi_racer_cpp --ros-args   --params-file "$B/c++2/ros/adp_mppi_racer/config/phase2_y.yaml"   -p timing_path:=/tmp/b-timing.csv   -p detail_log_path:=/tmp/b-detail.csv -p report_enabled:=true
# 별도 overlay shell
ros2 param dump /mppi_racer_cpp
ros2 param get /mppi_racer_cpp samples
ros2 param get /mppi_racer_cpp horizon
ros2 param get /mppi_racer_cpp control_rate
ros2 topic info /drive --verbose
```

위 config/phase2_y.yaml은 B 패키지 설정이다. 성능 측정에 쓴 A Step5 p2_y.yaml과 이름만으로 동일하다고 가정하지 않는다. 부하 재현은 A 고정 문서 커밋 `7b7aca3ded08ab3d7af31287ead3c5d15cb18e7e`의 `step5-prep-20261201/configs/p2_y.yaml`을 `/tmp/adp-load-y.yaml`로 준비하고 실제 service dump와 비교한다. 런타임 parameter 변경은 거부된다. 값 변경은 검증된 YAML로 재시작한다.

| 토픽 | 메시지 / 해석 |
|---|---|
| /global_waypoints_scaled | f110_msgs/WpntArray, vx_mps/d_left/d_right 등 |
| /car_state/pose | geometry_msgs/PoseStamped, quaternion→yaw |
| /car_state/odom | nav_msgs/Odometry, twist.linear.x |
| /perception/obstacles | f110_msgs/ObstacleArray, tracked |
| /perception/detection/raw_obstacles | 동일 타입, raw 옵션 활성 때만 구독 |
| /drive | ackermann_msgs/AckermannDriveStamped, float32 steer/speed, frame_id base_link |

구독/발행 depth10, 기본 reliable/volatile. is_static이면 vs/vd=0, d_right→d_lo/d_left→d_hi. 실제 frame authority/단위/시간원 검증은 별도 센서·TF 인수 사항이다. ROS header와 steady clock은 직접 차감하지 않는다.

## 5. 검증된 산출물과 시험 배포 분리

기존 실행 경로:
`/tmp/adp-acceptance-ros-install/adp_mppi_racer/lib/adp_mppi_racer/mppi_racer_cpp`

SHA-256: `99e0fa012bd266c9f7bbbc9fe2e15023381d3a65ac21c3cedebb1ed27a3a28da`

실제138개 파라미터 dump SHA-256: `0775664e279dcd27b56e1b4afbfe1cb3816ef49c766da08d769cd36add492050`

기존 검증 install은 `BUILD_TESTING=OFF`, **ADP_ACCEPTANCE_TESTS=ON**이어서 시험 실행 파일도 함께 설치돼 있다. 일반 `mppi_racer_cpp`에는 시험 macro가 없지만 그 install 전체를 운영 배포로 복사하면 안 된다. 위처럼 **새 build/install prefix**에 두 옵션 OFF로 빌드한다. 기존 prefix에서 OFF로만 바꾸면 남아 있는 이전 시험 실행 파일이 자동 삭제된다고 보장하지 않는다.

`mppi_racer_fault_test`와 test_reset/test_fault_*는 시험 전용이다. 운영 reset service는 없다. 설치 후 executables 목록에 운영 바이너리만 있는지 확인한다.

## 6. B 담당 함수와 Git 기여 근거

| 담당 범위 | 함수/파일 | 구현 커밋 |
|---|---|---|
| Phase1 그룹 | GroupPlanner::plan/clear_memory, group_planner.cpp, group_evaluator.hpp | 96845ffc4d53c3d028d68dcf217091e49101c244 |
| 관측/escape | RawConfirmer::update/confirmed, merge_obstacles, cond_decel_cap, ShieldStuckRelease::consider/reset/observe | d26fee1aea649cf300d3ea3034b80c713c9ddf15 |
| 노드 공개 결선 | ControlCore 입력/control/published, ROS Racer subscriptions/timer | 1648c8bef7032cfe56c3152f4c86f2842333637b |
| Phase2 | GroupPlanner merge/ramp/pair 및 NodeConfig/ROS params | 08ac1279d927996930ca6fc9d5de548256d1b7ee |
| 최종 보강 | reset_explicit, trace, stale, node 계측 및 시험 | d7b6b392089c35095112b4904de2e6ab89ebc00f |

`git log -- c++2/cpp/src`와 현재 소스로 확인했다. B 운영 함수 위에 팀장 요청 형식의 이름 담당 주석은 일괄 적용되지 않았다. 이번 문서 작업에서 원 작성자나 기여 이력을 바꾸지 않았다. 필요하면 이 표를 기준으로 주석만 별도 commit하는 안을 제안한다. 원 Python 알고리즘의 저자 표시는 보존한다.

## 7. 시험/새 이미지 인수 순서

1. 팀장이 ROS 메시지/overlay·race_stack 및 이미지 digest·설치 스크립트를 고정한다.
2. 새 컨테이너에서 운영 OFF 옵션 빌드와 패키지/파라미터/토픽 조회를 수행한다.
3. 별도 시험 prefix에서 BUILD_TESTING 및 ADP_ACCEPTANCE_TESTS를 켜고 격리 domain으로 시험한다. `build_acceptance_ros.sh`는 /work와 /tmp 개발 경로를 사용하므로 운영 installer가 아니다.
4. A/B 참조·동결 vectors·Python dependencies와 지도 외부 파일을 확보한 후 전체 회귀를 수행한다.
5. GT-free 센서/TF, /drive 단일성 및 성능·안전 잔여를 합의한 뒤 Berlin 승인 여부를 판단한다.

이번 작업에서는 새 이미지 설치·최종 installer·Berlin 평가를 완료했다고 보고하지 않는다. A 함수 주석/차체 형상 연구, 팀장 센서/TF 수정은 해당 담당자가 소유한다.

[ROS CMake](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/ros/adp_mppi_racer/CMakeLists.txt) · [실제 launch](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/ros/adp_mppi_racer/launch/cpp.launch.py) · [B CMake](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/CMakeLists.txt) · [A 설치 자료](https://github.com/juwjang/ADP/blob/2f56002ca53ffd423a754b405f1e8f0d9cef8fc3/a-followup-20261201/BUILD_DEPENDENCIES.md) · [실제 파라미터 dump](https://github.com/juwjang/ADP/blob/b662e6aa7ca569311388c9d61fcc57b6f575638a/c%2B%2B2/cpp/test/acceptance_parameters.json)
