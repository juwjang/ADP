# ST82 C++2 회귀 시험

- 제출 기준 `160c1f675e47d241b85d19276d92099d3564a0c2`, 실행 코드 `4cb05186762f478f3bab312f1db52fdd65588373`, 이식 확인 기준 `3325577bc20257c2d57f977ed04bb8ed22474734`.
- Core Ultra 7 155H, WSL2 Linux 6.18.33.2, Docker 29.1.3. 전용 `adp-st82-regression-b` 컨테이너는 `misys:forza_full`의 Ubuntu 22.04.4, GCC/G++ 9.5.0, CMake 3.22.1, Eigen 3.4.0, GoogleTest 1.11.0, nlohmann_json 3.10.5, Python 3.10, NumPy 1.24.4, pytest 6.2.5를 사용했다. JSON 헤더만 이 컨테이너에 추가했다. A 엔진은 같은 ST82 작업 트리의 `c++1/cpp`로 연결했다.
- 두 YAML의 ROS 파라미터 107개를 파싱해 값의 일치를 확인했다. 헤더는 `mppi_racer_cpp`와 `/**`다. K1024, 기본 T30, dt 0.05초, 기본 40 Hz, `st_imu=1`, `st_imu_acc_steps=1`, `grp_forget=0.5`, `raw_obstacles=1`, 확인 3프레임, 최소 크기 0이다. 그룹 계획·병합·전환·간격 비용이 켜지고 전환 잠금은 3.0 m, `grp_merge_stage=1`, `grp_reach_geo=5`, `grp_sliver_geo=2`, `grp_settle=1`이다.

## 시험 결과

| 항목 | 결과 |
| --- | --- |
| CMake Release 구성 및 `-j2` 빌드 | 종료 코드 0 |
| CTest | 등록 204, 실행 204, 통과 204, 실패 0, 건너뜀 0, 50.24초 |
| Python reference | 119 통과, 1 모듈 건너뜀, 68.09초 |
| ROS Humble Release 빌드 | 종료 코드 0, 실제 race_stack overlay와 새 `/tmp/st82-ros/install` 사용 |
| ROS smoke 기본 / off / y | 각 종료 코드 0, /drive 메시지 158 / 156 / 159개 |

CTest의 B 항목 10개 `B.PythonParity`, `B.ActualContinuous`, `B.ActualStep`, `B.ObservationsParity`, `B.EscapeParity`, `B.GroupExactEdges`, `B.Phase2Parity`, `B.Boundaries`, `B.ModuleEdges`, `B.ControlCore`가 모두 통과했다. CTest 항목에서 실행된 GoogleTest는 합계 355건이며, `B.ControlCore` 한 항목이 내부 시험 120개를 실행했다. 예를 들어 Phase 2 parity는 순차 비교 6,300회와 기능 조합 콜백 1,260회를 검사했다. Python 및 고정 벡터 비교 범위는 해당 시험 시나리오에 한정된다. 자료의 pytest 117개와 달리 현재 수치 환경에서는 119개가 통과했다. ROS overlay를 source하지 않은 순수 Python 실행에서 `test_node_publish.py`는 rclpy 모듈 조건으로 건너뛰었다.

smoke는 각각 ROS 도메인 183/184/185에서 K64/T10 원형 경로와 합성 메시지를 사용했다. 정상 양의 속도 명령, 단일 /drive 발행자, raw obstacle 구독, 웨이포인트 속도 변경 후 계속되는 제어, pose stale 시 조향·속도 0을 확인했다. off/y는 스크립트의 그룹·squeeze 파라미터 여섯 개를 서비스로 대조했다. ROS 바이너리 SHA256은 `bfc31bca948b508f833b6ced067ed74c6ae505d57ac4e0f7574e779884056ce9`이다.

## 담당 범위와 코드 동결

주성호 담당 표시는 이식 원본의 ControlCore, GroupPlanner 본체, raw 확인, 정지 해제, 조건부 감속, Frenet 및 adapter 정의를 기준으로 했다. `8039ac7`의 파일 복사와 `7fa67c6`의 본체 이동을 이력에서 확인했다. 현재 `GroupPlanner::plan` 진단 래퍼와 이후 확장된 잠금·간격·램프 옵션, 코어의 `grp_forget`, `forget_plan`, `ControlCore::imu` 전달 및 arc_escape는 장주원 담당으로 표시했다. 시험·parity 도구와 Python reference 사본의 검증은 주성호 담당이다. Python 알고리즘은 기존 원본이며 `ForgetPlanDropsTheLastPlanOnly`는 장주원 추가 시험이다.

기준 파일과 줄 단위로 비교해 추가한 한 줄 주석을 제외하면 기존 바이트가 그대로임을 확인했다. C++ 주석은 독립 줄에 있으며 줄 연속 문자와 실행부의 `__LINE__` 의존이 없음을 확인했다. `git diff --check`도 통과했다.

## 재현

```bash
ROOT=/work/adp-final-b
BUILD=/tmp/adp-st82-cpp2-release
cmake -S "$ROOT/c++2/cpp" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON -DADP_A_SOURCE="$ROOT/c++1/cpp"
cmake --build "$BUILD" -j2
ctest --test-dir "$BUILD" -N
ctest --test-dir "$BUILD" --output-on-failure -V
(cd "$ROOT/c++2/python_reference" && PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider)

source /opt/ros/humble/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
mkdir -p /tmp/st82-ros && cd /tmp/st82-ros
colcon build --base-paths "$ROOT/c++2/ros/adp_mppi_racer" \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DADP_A_SOURCE="$ROOT/c++1/cpp"
source install/setup.bash
ROS_DOMAIN_ID=183 python3 "$ROOT/c++2/ros/adp_mppi_racer/test/smoke.py"
ROS_DOMAIN_ID=184 python3 "$ROOT/c++2/ros/adp_mppi_racer/test/smoke.py" off
ROS_DOMAIN_ID=185 python3 "$ROOT/c++2/ros/adp_mppi_racer/test/smoke.py" y
```

smoke는 같은 임시 파일 이름을 쓰므로 각 실행 직후 node 로그와 CSV를 별도 경로로 보관했다. 원시 증거는 로컬 `ADP-st82-evidence`에 있다.
