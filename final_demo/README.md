# ADP 17조 최종 데모 (MPPI 플래너·제어기)

> 초안 12/9. `<!-- 채움 -->` 표시는 코드 동결(12/11 아침)과 최종 주행 뒤에 채운다.

---

## [레이스 스택 사용법]

모든 명령은 컨테이너 안 터미널에서 그대로 복사해 붙여 넣으면 된다. 환경 설정(`source`)은 스크립트가 알아서 한다.

### 0. 컨테이너 열기
수업에서 쓰던 `dkrun.sh`로 연다(`bash dkrun.sh misys:final_demo`). RViz 창이 뜨려면 이 스크립트처럼 호스트의 X11 소켓(`/tmp/.X11-unix`)과 `DISPLAY`가 컨테이너에 연결되어 있어야 한다. Windows(Docker Desktop)에서는 PowerShell이 아니라 WSL 터미널에서 실행해야 한다. PowerShell에서 만든 컨테이너는 X11 소켓이 비어 RViz가 `xcb` 오류로 꺼진다(그래도 주행은 그대로 된다).

컨테이너에는 GPU를 붙여서 연다. GPU가 없으면 RViz가 CPU로 화면을 그려(로그에 `MESA: error`, `libGL error`) RViz 혼자 CPU를 3~4코어 쓰고, 화면과 측위 화살표가 차를 늦게 따라간다. 주행 결과에는 영향이 없다.
- 실습실 `run.sh`(rootless Docker, CDI)로 열 때: `GPU=none`을 붙이지 말고 기본값으로 연다. 기본값이 GPU를 CDI(`nvidia.com/gpu=all`)로 붙인다. 예: `IMAGE=misys:final_demo NAME=forza_gpu ~/docker/run.sh`
- 데스크탑 WSL에서 `docker run`으로 직접 열 때: `--gpus all`을 넣는다. 예: `docker run -it --gpus all -e DISPLAY=$DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix misys:final_demo bash`
- 확인: 컨테이너 안에서 `nvidia-smi`가 GPU 이름을 보여 주면 된다.
- 실습실 408호 PC처럼 모니터 화면은 메인보드 내장 그래픽이 그리고 NVIDIA는 보조 GPU인 PC에서는, GPU를 붙여도 RViz가 CPU로 그린다(`top`에서 rviz2가 CPU 300% 이상). 이때는 실행 명령 앞에 두 변수를 붙이면 RViz가 NVIDIA로 그린다(12/12 실습실 PC에서 rviz2 CPU 340% → 40%, 주행 결과는 같음).
  ```bash
  __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia bash /home/misys/run_final_demo.sh 5
  ```
  NVIDIA가 직접 화면을 그리는 PC에서는 필요 없다. 이 변수로 RViz 창이 뜨지 않으면 변수 없이 실행한다(주행은 RViz와 상관없이 된다).

### 1. 실행 (설치가 끝난 `misys:final_demo` 이미지)
장애물 수를 첫 번째 값으로 준다(1, 3, 5). 두 번째 값은 장애물 배치 seed이고 빼거나 `-1`이면 매번 무작위다. 세 번째 값은 맵이고 빼면 `berlin`이다.
```bash
bash /home/misys/run_final_demo.sh 5
```
다른 맵에서 돌릴 때는 세 번째 값에 `race_stack/stack_master/maps`의 폴더 이름을 준다(seed를 비우려면 `-1`).
```bash
bash /home/misys/run_final_demo.sh 3 -1 hyhall12
```
- 맵을 바꿔도 MPPI 노드와 설정 파일(`config/st82_params.yaml`)은 그대로다. 맵에 따라 바뀌는 것은 지도, 레이싱 라인, 출발 위치뿐이다.
- 레이싱 라인: `berlin`은 우리 레이스라인(`final_demo/raceline`), 다른 맵은 그 맵 폴더의 `global_waypoints.json`(race manager가 장애물 배치와 채점에 쓰는 파일과 같다).
- 출발 위치: `berlin`은 아래처럼 `sim.yaml`에서 읽는다. 다른 맵은 `sim.yaml` 좌표가 Berlin 것이라 맞지 않으므로, 그 맵 레이싱 라인의 s = 0.5 m 점과 그 점의 접선 방향을 쓴다(12/11 공지의 출발 규칙).
- 시험한 맵(12/12, 장애물 1·3개): hyhall12, hall, hangar_1905_v0, teras, glc_ot_ez, GLC_smile_small, small_hall. small_hall은 레이싱 라인에 차가 돌 수 없는 꺾임(반지름 0.23 m)이 있어 그 자리에서 벽에 닿는다. hangar_1905_v0 폴더에는 `speed_scaling.yaml`이 없어 패키지의 것을 대신 쓴다(속도 배율은 스크립트가 정하므로 주행은 같다).
- 시뮬, PF 측위, 인식, MPPI 플래너·제어기, race manager가 순서대로 켜지고 RViz 창이 하나 뜬다(시뮬레이터 브리지 launch가 `forza_rviz.rviz`로 띄우는 창이고, 레이싱 라인·장애물·측위가 모두 보인다). 출발 위치 지정(RViz의 2D Pose Estimate와 같은 `/initialpose`)도 스크립트가 한다: 시뮬레이터가 차를 놓은 위치(`/bridge`의 `sx`, `sy`, `stheta`, 즉 `stack_master/config/SIM/sim.yaml`)를 읽어 PF를 그 위치로 맞추고, PF 출력이 그 위치에 모였는지만 확인한다(GT 미사용). 약 30초 뒤 차가 출발한다.
- 끝내려면 그 터미널에서 `Ctrl+C`를 누른다. 띄운 노드가 모두 정리된다.
- 결과: race manager 결과(json과 기록 화면 png)는 `/home/misys/final_demo_logs/<시각>_<맵>_obs<N>/race_result/`에, 노드 로그는 그 위 폴더에 남는다.
- race manager 기록 창(랩별 시간, 연속 랩 수, best, 세션, 경과 시간, 충돌 위치)이 주행이 시작되면 RViz와 따로 뜬다. 평가 때 이 창을 RViz 옆에 두면 lap count와 best lap을 바로 볼 수 있다.
- RViz는 실행 스크립트가 따로 띄우지 않는다. 예전 옵션 `--no-rviz`는 붙여도 무시된다(수업 브리지 launch에 RViz를 끄는 인자가 없다). 화면 없이 돌려도 RViz만 꺼지고 주행은 된다.

### 1-1. 충돌 뒤 재출발
충돌하면 차가 그 자리에 멈춘다. RViz 위쪽 도구 막대의 **2D Pose Estimate**를 누르고, 충돌 지점보다 **3.5~5 m 뒤**의 레이싱 라인 위를 클릭한 채 **진행 방향**으로 끌었다 놓는다. 시뮬레이터와 PF가 함께 그 자리로 옮겨지고 차가 바로 다시 출발한다(따로 명령을 칠 필요 없음). race manager는 충돌 지점보다 충분히 뒤로 옮겨야 새 기록 구간을 연다.
- 멀리 옮겨도 된다: 자기 위치가 트랙 경계 밖 0.5 m 넘게 벗어난 곳으로 잡히면 MPPI가 트랙 전체에서 위치를 다시 찾는다(충돌로 멈춘 동안 PF가 흘러가 있어도 같다).

### 1-2. 수업 배포 파일(sim.yaml, race manager) 적용
배포 압축 파일을 race_stack 루트에서 풀고 두 패키지를 다시 빌드한다(설치본이 복사본이라 빌드가 필요). 우리 설치 스크립트와 순서는 상관없다(같은 파일을 건드리지 않음).
```bash
cd /home/misys/forza_ws/race_stack && tar -xzf /경로/final_setting.tar.gz
source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select race_manager stack_master
```

### 2. 설치 (`misys:forza_full`에서 처음부터 만들 때)
```bash
cd /home/misys/ADP/final_demo && bash install_final_demo.sh
```
- 저장소가 없으면 스크립트가 직접 받는다: `bash install_final_demo.sh`만 있어도 된다(인터넷 필요). 받는 코드는 스크립트 맨 위 `ADP_COMMIT`의 커밋 하나로 고정된다. 이미 받아 둔 폴더로 설치하려면 `bash install_final_demo.sh --local /경로/ADP`(인터넷 불필요).
- 하는 일: race_stack 패치 7개 적용 → berlin 맵이 없으면 복사 → 바뀐 race_stack 패키지 빌드 → 시뮬레이터 numba 캐시 미리 만들기(f1tenth_gym 소스는 그대로, 첫 실행 출발 직후의 컴파일 멈춤 방지) → MPPI 노드(C++) 빌드 → `/home/misys/run_final_demo.sh` 설치. 여러 번 실행해도 된다.
- 설치가 끝나면 1번과 같이 실행한다.

### 3. 구성
| 노드 | 역할 |
|---|---|
| `mppi_racer` (`adp_mppi_racer/mppi_racer_cpp`) | MPPI 플래너·제어기. 그룹 계획(장애물 쪽 선택·옆 이동 램프)을 비용의 기준 경로로 쓰고, 1024개 표본의 가중 평균으로 조향·속도를 낸다 |
| `particle_filter` | 자차 위치(PF). GT를 쓰지 않는다 |
| `state_estimation` (EKF) | 속도 추정. GT 대신 `speed_estimator` 입력 |
| `perception` / `perception_cpp` | 라이다 장애물 탐지·추적 |
| `speed_scaler`, `frenet_odom_republisher`(파이썬판), `global_republisher` | race_stack 기본 노드(일부 수정, 아래 표) |

설정 파일은 하나다: `final_demo/config/st82_params.yaml`(값은 `c++2/ros/adp_mppi_racer/config/phase2_st82.yaml`과 같고, 노드 이름과 무관하게 적용되도록 머리만 `/**:`). 장애물 수에 따라 바꾸지 않는다.

---

## [변경 사항들]

race_stack(`misys:forza_full` 기준) 변경은 모두 `final_demo/race_stack_changes/`의 패치로 들어 있다. F1Tenth Gym과 race manager는 고치지 않았다.

| 패치 | 파일 | 내용 | 이유 |
|---|---|---|---|
| 01 | `perception_cpp/src/detect.cpp` | 탐지 좌표 변환을 PF 위치 기준 TF로 | GT 위치 사용 제거 |
| 02 | `state_estimation/` (launch, `config/ekf_gt_free.yaml`, `speed_estimator.py` 새 파일 등 5개) | EKF 속도 입력을 GT에서 자체 추정으로 교체 | GT 사용 제거 |
| 03 | `particle_filter/particle_filter.py`, `config/localize.yaml` | odom 끊김·튐 보호, 밀린 odom 따라잡기(`odom_catchup`) | 계산이 밀릴 때 위치가 튀어 벽에 닿던 문제 |
| 04 | `perception/tracking.py`, `perception_cpp/src/tracking.cpp` | 지난 랩의 정적 장애물 기억을 랩마다 비움 | 장애물이 랩마다 옮겨지므로 남은 기억이 가짜 장애물이 됨 |
| 05 | `frenet_odom_republisher_node.py` | 위치를 짧게 앞당기는 `pose_lead_s`(기본 0.04초) | PF 지연 보정 |
| 06 | `speed_scaler.py` | 웨이포인트 메시지 복사 후 배율 적용 | 원본 메시지를 덮어써 배율이 겹쳐 적용되던 문제 |
| 07 | `global_trajectory_publisher.py` | 레이스라인·트랙 경계 마커를 2초마다 다시 보냄(주행 노드는 이 마커를 읽지 않음) | 시작 때 한 번만 보내서 RViz가 늦게 켜지면 레이스라인이 안 보이던 문제 |

새로 만든 것

| 위치 | 내용 |
|---|---|
| `c++1/cpp` | MPPI 수치 핵심(표본 생성, 차량 모델, 비용, 가중 평균) |
| `c++2/cpp`, `c++2/ros/adp_mppi_racer` | 그룹 계획, 쉴드(안전 필터), 멈춤 재출발, 인식 확정, ROS 노드 |
| `final_demo/launch/adp_base_system_launch.xml` | 기본 시스템 launch. 레이스라인 파일 위치(`raceline_dir`) 인자 추가, 시뮬에서 frenet 노드를 C++판(`frenet_odom_republisher_cpp`) 대신 파이썬판(`frenet_odom_republisher_node`, PF 위치·`pose_lead_s`)으로 띄움 |
| `final_demo/launch/final_demo_mppi.launch.xml` | MPPI 노드와 인식 노드 |
| `final_demo/raceline/global_waypoints.json` | 우리가 만든 Berlin 레이스라인(속도 프로파일 포함) |
| `final_demo/tools/init_pose.py` | 출발 위치 지정과 PF 수렴 확인(위치는 시뮬레이터 설정에서 읽음, 확인은 PF 출력만 사용) |

MUX가 아닌 이유: 플래너·제어기는 MPPI 하나다. 명령은 매 주기 표본 전체의 가중 평균 하나이고(`c++1/cpp/src/mppi_step.cpp`), 두 제어기 출력 중 하나를 고르는 선택기가 없다. PP 조향은 표본 일부의 출발점(표본 분포)으로만 쓰이고, 쉴드는 최종 궤적이 곧 부딪힐 때 속도만 제한하는 안전 필터다. <!-- 채움: 발동 빈도 수치 -->

하드코딩 없음: 주행 코드에 구간(s)·좌표·웨이포인트 인덱스·seed·장애물 수에 따른 분기가 없다. <!-- 채움: 검색 결과 -->

---

## [내부 조사가 요구되는 파일들]

<!-- 채움: work/ho_1209/README_담당표_초안.md 의 표를 팀원 커밋 뒤 실제 경로로 옮긴다 -->

---

## [자체 평가 결과]

조건: Berlin, 장애물 1·3·5개, 같은 설정 파일, 3분 또는 10랩. 이 README의 사용법 그대로 실행.

| 장애물 | 최고 랩(초) | 연속 무충돌 랩 | 충돌 | 비고 |
|---|---|---|---|---|
| 1 | 9.55 | 10 | 0 | seed 2183, 첫 세션 10랩 안의 best |
| 3 | 9.85 | 10 | 0 | seed 2184, 첫 세션 10랩 안의 best |
| 5 | 9.90 | 10 | 0 | seed 2185, 첫 세션 10랩 안의 best |

```
obs1_best_lap_time: 9.55
obs1_highest_lap_count: 10
obs3_best_lap_time: 9.85
obs3_highest_lap_count: 10
obs5_best_lap_time: 9.90
obs5_highest_lap_count: 10
```

- best lap은 공지대로 highest lap count를 낸 그 run(첫 세션 10랩) 안의 값이다. 숫자는 race manager 기록(scorer)의 값이다.
- 시험 PC: 문화관 408호 평가 PC(RTX 4090, Ubuntu 24.04, rootless Docker), 2026-12-12. 깨끗한 `misys:forza_full` 컨테이너에 수업 배포 파일(sim.yaml, race manager)을 적용하고 `install_final_demo.sh`로 설치한 뒤 위 1절 명령으로 실행했다(RViz는 0절의 GPU 실행 줄 사용).
- 영상: `final_demo.mp4`(위 세 run을 1·3·5개 순서로 이어 붙임, RViz와 race manager 기록 창을 함께 녹화). 각 run은 출발 대기("waiting for first lap")부터 첫 세션 10랩이 끝난 직후까지만 남기고, 실행 명령 입력·창 배치·종료 장면은 잘라 냈다.

### 한계와 추후 과제
- 급커브 출구에서 엇갈린 상자가 늦게 보이면 피할 쪽을 바꾸거나 천천히 지나가는 랩이 있다(장애물 3개 조건 랩의 약 13%, 5개 조건 약 17%, 평균 랩당 0.2~0.3초 손실). 쪽 선택 규칙으로 고치면 같은 커브의 다른 배치에서 충돌이나 멈춤이 생겨, 무충돌을 우선해 그대로 두었다. 다음 단계는 인식 쪽(가려진 구간 예측, 더 이른 탐지)에서 푸는 것이다.
