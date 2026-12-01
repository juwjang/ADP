# 팀장 설치 스크립트용 · A 코어 / A+B 빌드 입력

2026-12-01 · 기존 `adp_cpp_dev`의 설치 버전, 현재 A/B CMake, 보존된 Release cache·compile 감사·colcon 로그를 대조했다. 이 문서의 명령은 기존 고정 worktree를 읽고 **새 출력 경로**에 재현하는 용도다. 이번 회차의 실행 시험은 독립 Python 분석기다. C++ 재빌드 및 새 이미지에서의 설치는 각각 기존 기록과 후속 A-09로 구분한다.

## 이미지에 설치된 것

Ubuntu 22.04.4 LTS, 사용자 misys, ROS Humble. 이미지 ID와 각 worktree의 전체 SHA는 [검증 근거](VALIDATION.md)에 있다. 아래는 개발 컨테이너의 현재 설치 상태다. 깨끗한 `misys:forza_full` 이미지에 처음부터 들어 있었는지 여부는 팀장 스크립트 재현 때 확인한다.

| 사용 지점 | 필요 입력 및 확인한 버전 |
|---|---|
| A 운영 정적 라이브러리 | C++17, CMake ≥3.22, Eigen3 ≥3.4 (NO_MODULE). apt `build-essential` 12.9ubuntu3, `gcc-9/g++-9` 9.5.0-1ubuntu1~22.04.1, `cmake` 3.22.1-1ubuntu1.22.04.2, `make` 4.3-4.1build1, `libeigen3-dev` 3.4.0-2ubuntu2. 기본 gcc/g++ 실제 출력 9.5.0. |
| B 운영 ROS 패키지 | `python3-colcon-common-extensions` 0.3.0-100, colcon-core 0.21.3, `ament_cmake` 1.3.14, `rclcpp` 16.0.21, `geometry_msgs/nav_msgs` 각각 4.9.2, `ackermann_msgs` 2.0.2, `f110_msgs` 0.0.0(워크스페이스 패키지). launch 의존 `ros-humble-launch-ros` 0.19.14. apt ROS 이름은 `ros-humble-{ament-cmake,rclcpp,geometry-msgs,nav-msgs,ackermann-msgs}`. |
| BUILD_TESTING=ON 추가 | `libgtest-dev` 1.11.0-3, `nlohmann-json3-dev` 3.10.5-2 (A 최소 3.10), Python3 Interpreter 3.10.12. 생성기·참조 소스와 동결 벡터가 필요하다. |
| Python 차등 및 fixture 생성 | NumPy 1.24.4, SciPy 1.15.3(CubicSpline), Numba 0.60.0, llvmlite 0.43.0(ST 가속 참조), pytest 6.2.5(참조 테스트 모듈). NumPy·SciPy·Numba·pytest를 실제 import했다. PyYAML은 설치 버전 5.4.1로 ROS/설정 도구에 쓰인다. A C++ 운영 빌드에는 Python 수치 스택을 요청하는 CMake 구문이 없다. |
| 이번 분석기 | Python ≥3.10 표준 라이브러리와 저장소의 Step 5 `timing.py/restore_gaps.py`. 신규 apt/pip 패키지 0개. |

세 base overlay를 순서대로 적용하고 `ros2 pkg prefix`로 조회했다. ament_cmake/rclcpp/geometry_msgs/nav_msgs는 `/opt/ros/humble`, ackermann_msgs는 `/home/misys/f1tenth_ws/install/ackermann_msgs`, f110_msgs는 `/home/misys/forza_ws/race_stack/install/f110_msgs`에서 선택됐다. apt로 같은 메시지 패키지가 있어도 실제 선택된 overlay를 기록해야 한다.

## 의존성의 출처

- A의 `mppi_contract`는 공개 헤더, `mppi_core`는 Eigen을 private으로 링크하는 정적 코어다. CTest 블록 안에서만 GTest·nlohmann_json·Python3를 찾는다. 테스트 생성기가 `c++1/python_reference`, 테스트 파일, `docs/handover/vectors`를 상대 경로로 참조한다. [A CMake](../c++1/cpp/CMakeLists.txt)
- B CMake는 `ADP_A_SOURCE`를 `add_subdirectory`로 포함한다. 그룹·adapter·관측·escape와 코어가 `mppi_control`로 결선된다. B.Phase2Parity의 기준은 A worktree의 `mppi/phase2`다. ROS CMake는 B cpp를 포함해 실행 파일 `mppi_racer_cpp`, launch 및 config를 설치한다. [B CMake](https://github.com/juwjang/ADP/blob/3325577bc20257c2d57f977ed04bb8ed22474734/c%2B%2B2/cpp/CMakeLists.txt) · [ROS CMake](https://github.com/juwjang/ADP/blob/3325577bc20257c2d57f977ed04bb8ed22474734/c%2B%2B2/ros/adp_mppi_racer/CMakeLists.txt) · [package.xml](https://github.com/juwjang/ADP/blob/3325577bc20257c2d57f977ed04bb8ed22474734/c%2B%2B2/ros/adp_mppi_racer/package.xml)
- 보존 `evidence/release2/CMakeCache.txt`는 BUILD_TESTING=ON, `evidence/ros/build/adp_mppi_racer/CMakeCache.txt`는 OFF다. 둘 다 Release, C++17, 동일 A 소스와 `-O3 -DNDEBUG -fno-fast-math -ffp-contract=off`다. 기존 compile 감사에서 Phase 2 공동 44개, ROS 15개 번역 단위를 확인했다(A `-std=c++17`, B에서 GNU 확장 모드 사용 가능). 과거 공동 CTest 188/188, ROS colcon 1패키지 성공이다. [실행된 공동 Release 스크립트](../joint-verification-20261201/release.sh) · [실행된 ROS 빌드 스크립트](../joint-verification-20261201/ros.sh) · [기존 실행 결과](../joint-verification-20261201/REPORT.md)

## 재현 명령

기존 컨테이너 **안의 새 Bash**에서 공통 변수를 먼저 설정한다. 아래는 과거와 동일한 수치 코어 A `80ad37c`, B `3325577`을 지정한다. 현재 A 작업 트리와 원격 정정판의 `c++1/cpp` 트리 객체도 이 A와 같다. 새 B가 확정되면 그 worktree와 SHA를 따로 기록한다. 다음 명령 묶음 자체는 이번에 미실행이다.

```bash
J=/home/misys/shared_dir/adp-joint-20261201
A="$J/a2"
B="$J/b2"
OUT=$(mktemp -d /home/misys/shared_dir/adp-build-XXXXXX)
export PYTHONDONTWRITEBYTECODE=1 NUMBA_CACHE_DIR="$OUT/numba"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
flags=(-DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_COMPILER=/usr/bin/g++
       -DCMAKE_CXX_STANDARD=17 -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
       '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG -fno-fast-math -ffp-contract=off')
```

**A 단독**에서는 운영 라이브러리 또는 회귀가 필요한 경우에 해당하는 블록을 고른다.

```bash
cmake -S "$A/c++1/cpp" -B "$OUT/a-core" "${flags[@]}" -DBUILD_TESTING=OFF
cmake --build "$OUT/a-core" --target mppi_core -j2

cmake -S "$A/c++1/cpp" -B "$OUT/a-test" "${flags[@]}" -DBUILD_TESTING=ON
cmake --build "$OUT/a-test" -j2
ctest --test-dir "$OUT/a-test" --output-on-failure
```

**A/B 공동 회귀**는 B CMake를 진입점으로 쓴다. 이 구성에는 A 회귀도 포함된다.

```bash
cmake -S "$B/c++2/cpp" -B "$OUT/ab-test" "${flags[@]}" \
  -DADP_A_SOURCE="$A/c++1/cpp" -DBUILD_TESTING=ON
cmake --build "$OUT/ab-test" -j2
ctest --test-dir "$OUT/ab-test" --output-on-failure
```

**운영 ROS 빌드**는 base overlay 세 개만 적용한 셸에서 수행한다. 동일 셸에 공통 변수와 flags가 필요하다.

```bash
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon --log-base "$OUT/colcon-log" build \
  --base-paths "$B/c++2/ros/adp_mppi_racer" --packages-select adp_mppi_racer \
  --build-base "$OUT/ros-build" --install-base "$OUT/install" \
  --cmake-args "${flags[@]}" -DADP_A_SOURCE="$A/c++1/cpp" -DBUILD_TESTING=OFF
source "$OUT/install/local_setup.bash"
ros2 pkg prefix adp_mppi_racer
ros2 pkg executables adp_mppi_racer
```

예상 prefix는 `$OUT/install/adp_mppi_racer`, executable은 `mppi_racer_cpp`다. 이번 설치 패키지 조사만으로 새 컨테이너 설치 성공 여부를 판정할 수 없다. 팀장 `install_final_demo.sh`와 README가 완성되면 새 컨테이너로 A-09를 수행한다.

## 담당 함수와 검증 기여

A의 기여는 기존 Python CPU 알고리즘을 기준으로 한 C++17 이식·최적화·수치 검증과 이번 독립 분석기다. 아래는 통합 담당자가 소스에서 찾을 수 있는 진입점이다. 원래 Python 알고리즘의 저자 표시는 기존 자료를 따른다.

| 담당 | 함수와 파일 | 추적 근거 |
|---|---|---|
| A 이주환 · Track | `TrackGeometry::{locate,project,s_diff}`, `PeriodicSpline::evaluate`, `track.cpp/periodic_spline.cpp` | `8ded870`, SciPy 차등, Step 5 Berlin 기하 |
| A · Model | `rollout_with_steering_lag,rollout_st,rollout_st_fast,st_kernel`, `model.cpp` | `287792e`, NumPy/Numba 기준 |
| A · Costs | `bounds_cost,wall_hit_cost,obstacle_gaps,time_to_collision,side_room,shield_command`, `costs.cpp` | `5d62eeb`, 시간별 장애물 예측 재사용 `f4b4e45` |
| A · Command | `SteeringObserver::{estimate,command},speed_command,lowpass,predict_state`, `command.cpp` | `d2edd85`, observer replay |
| A · MPPI | `MPPI::frenet,stage_costs,obstacle_margins,make_candidates,run_step,step_traced`, `mppi{,_stage,_step}.cpp` | `00fa3a6,9ee2c60,3a9ce7b,80ad37c`, OFF·ON·연속 벡터 |
| A · 수치 검증 | `numpy_sum,nearest_even,matches_reference` (`numeric.cpp`), `cpp/tools/*_reference.py`, `cpp/test/{continuous_test,step_test}.cpp` | 동결 벡터·오차·동일성 기준, Step 4 결선 증거 |
| A · 이번 계측 분석 | `load_events,read_callback,native,metric,scope,legacy,analyze` 및 L01~L11·F01~F06 | [분석기](timing_analyze.py) · [검증](test_timing_analyze.py) |

B 소유 범위는 GroupPlanner, raw 확인/병합, ControlCore와 ROS publish다. 팀장 소유 범위는 설치 스크립트, 평가용 센서·TF 경로 조사다. 함수 대응 전체 표 및 커밋 근거는 기존 A 인계서에 있다. [기여 이력](../c++1/HANDOVER_CURRENT.md#part-7) · [함수 대응표](../c++1/HANDOVER_CURRENT.md#part-10)

팀장이 요청한 함수 위의 `함수명은 이름 담당` 주석은 기존 A 운영 소스에 아직 반영되지 않았다. 신규 분석기의 첫 줄에는 모듈 담당자가 적혀 있다. 위 표와 커밋 이력은 함수 담당 확인 자료다. 함수별 소스 주석 반영은 별도 작업으로 남아 있다.
