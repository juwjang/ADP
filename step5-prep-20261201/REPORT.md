# Step 5 준비 결과 · 2026-12-01 · 이주환 환경

**실제 Berlin 입력에 대한 A 기하 동등성은 PASS다.** 세 비교군의 C++ 설정과 오프라인 배치표를 준비했다. 폐루프 실행 횟수는 0회다. 정식 주행은 **BLOCKED**다. B의 최종 노드 인수와 평가용 센서 경로 확인이 남았다. 주행 성적과 ROS 25 ms 달성 여부는 미측정이다.

| 기준 | A | B |
|---|---|---|
| Phase 1 / BASE | `f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029` | `1648c8bef7032cfe56c3152f4c86f2842333637b` |
| Phase 2 / OFF·Y 조사 기준 | `80ad37c9aa0b9e618c76e59eeefcb6db3750082c` | `3325577bc20257c2d57f977ed04bb8ed22474734` |

현재 작업 브랜치는 `이주환`, 문서 HEAD는 `2d2128336c411df48e9ea901ab290fffdfb6ed8d`다. 컨테이너는 기존 `adp_cpp_dev`, 이미지 `misys:forza_full`, 사용자 `misys`다. GCC 9.5.0, CMake 3.22.1, Python 3.10.12, NumPy 1.24.4, SciPy 1.15.3, ROS Humble을 확인했다. 아래에서 `D=/home/misys/shared_dir/adp-step5-prep-20261201`, `J=/home/misys/shared_dir/adp-joint-20261201`, `K=/home/misys/ADP/step5-prep-20261201`이다. WSL에서는 각각 `/home/leejuwhan/shared_dir`, `/home/leejuwhan/projects/ADP`에 대응한다. 네 detached worktree는 `$J/{a1,b1,a2,b2}`다.

## 1. Berlin 입력과 평가 환경

사용자가 제공한 Windows `C:\Users\leejuwhan\Downloads\berlin-map\berlin`의 네 파일을 `$D/berlin`에 보존했다. 설치된 stack_master의 기본 지도 목록에 Berlin 묶음이 없어 `prepare_view.sh`가 신규 shared 경로에 stack_master 패키지 및 지도 디렉터리의 심볼릭 링크를 구성한다. 기존 base launch와 race_manager launch의 `$(find-pkg-prefix stack_master)/../../stack_master/maps/berlin`이 모두 같은 묶음을 찾는다. Gym의 별도 동명 PNG와 raceline 최적화용 폭 CSV는 입력에서 제외했다. 제공 파일이 최종 평가장 배포본과 같은지는 주최 측 지문 대조가 필요하다.

| 파일 | SHA-256 | 내용 |
|---|---|---|
| berlin.png | `602a42492f89f615a07b8cb3e1c53fedafacc891d6ee7579f08591ac1e415996` | 600×600 픽셀 |
| berlin.yaml | `abaac583c0936cfe65ccfb2b59622fee52303bf77bfd142b14168dada3114f98` | 0.04 m/pixel, 원점 (−9.285232, −21.2166344, 0) |
| global_waypoints.json | `54383bafeb40ead8dd615671c55285b1dac8821408734181805dcca76b2122ec` | IQP 경로·속도·폭, 별도 centerline·shortest path 포함 |
| speed_scaling.yaml | `cbd5d487c49a14b62c7989227e915f1fe4bcb5d9383b058f39cd2de1acf817d8` | 시작 global_limit=0.50 |

**실행 확인.** 설치된 Gym 지도 선택 함수가 berlin.yaml을 선택했다. global_planner의 실제 `read_global_waypoints`로 JSON을 ROS 메시지로 역직렬화해 489행의 모든 메시지 필드를 원본과 대조했다. race_manager의 별도 Track reader도 같은 IQP 경로·폭·길이를 읽었다. 실제 ROS 그래프에서 Berlin 메시지를 흘리는 시험은 예비 주행에서 수행한다. [지도 판독 로그](/home/leejuwhan/shared_dir/adp-step5-prep-20261201/map-check.log)

**소스 추적.** `global_traj_wpnts_iqp.wpnts → global_trajectory_publisher → /global_waypoints → speed_scaler → /global_waypoints_scaled → mppi_racer_cpp`. Wpnt 선언 순서는 `id`(int32), `s_m,d_m,x_m,y_m,d_right,d_left,psi_rad,kappa_radpm,vx_mps,ax_mps2`(double)다. 처음 여섯 실수는 m, 이후 rad, rad/m, m/s, m/s²다. C++ 입력 순서는 x, y, vx, **left, right**다. 소스 순서와 id 0…488을 유지한다. IQP의 vx는 3.3710…10.5726 m/s, 왼쪽 폭 0.4519…3.4365 m, 오른쪽 폭 0.4444…2.9810 m다. 수정된 기존 `sim_kit/codex_speed_scaler`의 실제 모듈 선택과 반복 호출 시 원본 속도 보존 시험 2개가 통과했다. 설치본의 얕은 복사를 쓰면 같은 메시지의 vx가 반복 축소될 수 있다.

**센서 연결.** base_system은 Gym, EKF, PF, Frenet republisher, global planner, speed scaler를 띄운다. C++ detect와 Python tracking을 별도 실행한다. PF pose는 `/pf/viz/inferred_pose → /car_state/pose`, EKF twist는 `/early_fusion/odom → /car_state/odom`을 거친다. **현재 설치된 `state_estimation/config/ekf_sim.yaml`은 `odom0=/car_state/odom_GT`에서 vx·vy를 융합한다.** bridge는 시뮬레이터 속도와 IMU 값을 발행한다. 센서 공분산 또는 PF 내부 확률 모델만으로 평가용 IMU·odom 노이즈가 적용되었다고 확인할 수 없다. 정식 조건에는 팀이 허용한 noisy odom/IMU 토픽, 설정 또는 제공 overlay, seed/변동 정책, GT 정답의 격리 근거가 필요하다. Gym·race manager 내부 수정은 필요하지 않다. 설치된 Gym/PF 의존성 import와 launch 인자 파싱은 성공했다. RViz를 포함한 GUI·PF 수렴·센서 유량은 실주행 전 확인 대상이다.

## 2. 실행 도구의 호환성

| 원래 도구 | 확인한 동작과 재사용 범위 |
|---|---|
| EV2_run.sh | 홈의 EV2 사본과 race_stack 활성화 스크립트 호출. 해당 활성화 스크립트가 사용자 site-packages의 easy-install.pth를 기록한다. 준비 키트는 기존 overlay와 실제 import 경로를 선택한다. |
| EV2_sim_eval.py / codex_mppi_launch.xml | Python 패키지와 노드명 `mppi_racer`, 임시 YAML·도구 경로, 고정 domain 37. Python launch는 inline 값 뒤의 extra YAML이 우선한다. 기존 `--seed`는 spawner, MPPI launch seed는 2026이다. 2초마다 scorer 로그를 검사하고 최초 접촉에서 중단한다. |
| EV1_posecmp.py / EV1_score.py | 전자는 GT/PF 진단 recorder다. 정식 주행에서는 실행하지 않는다. 후자는 종료 후 race_result JSON의 개별 랩·선두 연속 무충돌·best·충돌 종류를 읽는다. posecmp 없는 경우 GT 기반 교착·충돌 후 정지는 이 도구에서 산출 불가다. |
| scene_ab.sh | 기존 BASE와 실험 배율 참고. Python runner, 프로세스 종료 및 공유메모리 정리 경로가 있어 실행하지 않았다. |
| 신규 C++ 키트 | YAML 루트 `mppi_racer_cpp`. 독립 XML은 YAML 후 log/profile 경로를 지정한다. 주행 감독 도구는 인식·스코어러 준비 후 동일한 바이너리를 직접 시작한다. 이 경우 ROS 순서는 선언 기본값 → params-file → 명시적 마지막 `-p`다. |

세 launch에 `--show-args` 성공. Phase 1 C++ 패키지는 신규 Release colcon build 1/1 성공, `ADP_A_SOURCE=$J/a1/c++1/cpp`, 실제 소스 `$J/b1/c++2/ros/adp_mppi_racer`다. Phase 2는 Step 4의 install을 재사용했다. 두 바이너리 모두 격리 도메인에서 센서 없이 실행해 파라미터 서비스를 읽었다. [Phase 1 빌드 로그](/home/leejuwhan/shared_dir/adp-step5-prep-20261201/build1.log)

## 3. 실행 명령

아래 명령은 컨테이너의 misys 셸 기준이다. 초기 셸은 `docker exec -it -u misys adp_cpp_dev bash`로 연다. `setup_paths.sh`가 Humble → f1tenth_ws → race_stack → 선택한 A/B install을 적용하고 map view와 기존 scaler를 선택한다.

```bash
K=/home/misys/ADP/step5-prep-20261201
D=/home/misys/shared_dir/adp-step5-prep-20261201
J=/home/misys/shared_dir/adp-joint-20261201
source "$K/setup_paths.sh" p2_y
ros2 pkg prefix adp_mppi_racer
ros2 launch "$K/cpp_eval_launch.xml" --show-args
```

**인수 이후** 한 run은 아래 명령으로 시작한다. `ACCEPTED_BASE_XML`, `ACCEPTED_P2_INSTALL`, `START_X/Y/YAW`는 팀이 확인한 값으로 지정한다. 현재 base launch는 `$(ros2 pkg prefix --share stack_master)/launch/base_system_launch.xml`이며 위의 odom 연결이 남아 있다. 이전 EV2의 Berlin 초기 pose는 (0.465, 0.303, −0.194), Gym sim.yaml 초기값은 (0.5, 1.25, −0.7)로 다르다. raceline 0번도 제3의 위치다. 고정 출발 조건은 맵 내 유효 위치·차량 방향·PF 수렴을 예비 시험에서 확인한다.

```bash
export ROS_DOMAIN_ID=73
export BERLIN_BASE_LAUNCH="${ACCEPTED_BASE_XML:?}" ADP_P2_INSTALL="${ACCEPTED_P2_INSTALL:?}"
export PF_X="${START_X:?}" PF_Y="${START_Y:?}" PF_YAW="${START_YAW:?}"
# 예비 1회 예시. 신규 run 경로만 허용한다.
bash "$K/run_trial.sh" p2_off 2026 1 0.7 "$D/pilot-off-01" --laps 1 --seconds 30 --profile
# 정식 행 예시. 동일 arm/seed/count/scale 조합의 각 반복은 서로 다른 경로를 사용한다.
bash "$K/run_trial.sh" p2_y 2028 3 0.8 "$D/formal-y-2028-3-r1" --laps 10 --seconds 180 --profile
```

`run_trial.sh`는 빈 격리 domain에서 base를 띄우고 scale=0 상태에서 원래 EV2의 출발 전 PF/GT 검사만 수행한다(1 s 대기, 오차 0.1 m/0.05 rad 이내 2 s). 그 검사 프로세스는 컨트롤러 시작 전에 종료한다. 이후 인식, scorer·spawner를 띄우고 배율/초기 배치를 확인한다. 차에는 PF/odom·scaled waypoint·raw/tracked만 연결한다. 별도 단독 결선 명령은 `ros2 launch "$K/cpp_eval_launch.xml" config:="$K/configs/p2_y.yaml" log_path:="$OUT/trace.csv" profile_path:="$OUT/profile.csv"`다. 이 결선 명령은 인식도 시작하므로 감독 스크립트와 동시 실행하면 안 된다. domain·입력 부재 경로와 설정 서비스는 검증했고 전체 start→drive→finish 경로의 확인은 예비 시험에 남았다.

## 4. TrackGeometry 독립 검증 결과

Python 기준은 고정 A2의 Track/MPPI와 SciPy 주기 CubicSpline이다. A1의 Python Track 소스도 A2와 동일했다. 두 C++ 관찰 실행 파일은 각 커밋의 헤더와 Step 4의 대응하는 Release libmppi_core.a에 개별 연결했다. 원본 waypoint를 각각 읽고 양 끝점 거리가 1 mm 미만이면 마지막 행을 제거했다. **489행 → 488행 → 균일점 488개, 길이 48.783921070650806 m**. 선형 vx·양측 폭, 주기 위치·방향·곡률, 전역 locate, 로컬 후보 project, 부호 있는 d 및 s_diff, PP와 속도 갱신을 대조했다.

투영 1,955점은 모든 균일점에서 중앙·양측 폭의 98%·다음 점까지의 37%와 seam ±1 mm/정확한 seam이다. spline 491점, s_diff 8쌍, PP는 균일 분포 및 |곡률| 상위 약 5%를 합친 91상태×30 step이다. PP는 원본 조향열과 0-offset dref 관찰 호출에서 복원한 목표 인덱스·좌표를 모두 대조했다. 형상을 유지한 vx×0.7 업데이트는 검증 입력이다. 역변환 측은 중심선·법선으로 (s,d)에서 xy를 구성해 실제 project 결과를 대조했다.

| 항목 | 두 C++ 각각의 최대 절대오차 | 최대 상대오차¹ |
|---|---:|---:|
| 입력 배열·knots·length·spacing·n·s, x·y 및 구간 내부 spline xy | 0 | 0 |
| yaw·speed·left·right | 0 | 0 |
| curvature | 5.551115123125783e−17 | 2.4443482788515146e−16 |
| locate·project_idx·project_s·project_d·s_diff | 0 | 0 |
| 갱신 후 speed·x·y | 0 | 0 |
| PP steer·guided steer·목표 idx·목표 xy | 0 | 0 |

¹ 기준값이 0이 아닌 원소에 대한 최대 상대오차. 정수·인덱스·shape는 정확 일치, 실수에는 Step 4 strict의 유한값 계약 `abs(a-r) <= 1e-12 + 1e-9*abs(r)`을 사용했다. 기존 Track 테스트의 랩 경계 탐색과 nextafter(left)/start 비교를 참고했고 이 입력에는 완화가 필요하지 않았다. seam 앞·정확한 seam·직후의 project_s는 각각 48.78292107065081, 0, 0.0009999999999997192 m다. s=0과 s=L의 spline xy가 같고 양 방향 반 랩의 s_diff는 모두 −L/2다. 최초 불일치 없음. C++ 페이로드 두 개(각 495,657 B)의 SHA-256은 모두 `b6c33a725093bf3e822dbbbe8ed0b8a90afe7b2e33fe86c346d6aceeb5327728`이다. [필드별 원소 수와 최대오차](geometry-results.json)

## 5. 기존 skip 두 건

원래 `test_combo.py::test_hairpin`이 찾는 Windows 리터럴 `D:\2-2\ADP\berlin\global_waypoints.json`을 Linux의 새 시험 디렉터리에서 공급 파일로 링크했다. 원본 테스트 **PASS**. `test_old_merge_byte_equivalence`는 고정 A 루트 상대 `merge/pkg_h4_merge/mppi_racer/group_plan.py`가 없어 **SKIP**. 과거 merge 패키지 원본을 제공받아 신규 격리 트리에서 바이트 비교를 수행하면 된다. 합성 Berlin 입력은 사용하지 않았다. [원본 pytest 로그](/home/leejuwhan/shared_dir/adp-step5-prep-20261201/skip-check.log)

## 6. BASE / OFF / Y 전체 설정

`INSTALL.md`와 `scene_ab.sh`의 BASE 문자열이 같은지 검사했고 `PHASE2.md`의 Y를 그 위에 적용했다. 실제 ROS 서비스는 Phase 1에서 129개, Phase 2에서 135개 파라미터를 반환했다(ROS 자체 QoS 4개와 use_sim_time 포함). 5회 조회로 각 버전 선언 기본값과 세 YAML 적용값을 얻었다. 전체 행에 ROS 타입, 두 Python 원본의 동명 선언 기본값, 각 arm 유효값을 기록했다. Python escape_*는 활성 분기에서 선언되며 C++에서는 항상 조회된다. `-`는 미선언, `""`는 빈 문자열이다. 기존 Python 실행 문자열의 `gpu=0`은 고정 CPU 노드들에 선언이 없어 전달에서 제외했다. [전체 파라미터 표](configs/parameters.csv) · [실제 서비스 응답](/home/leejuwhan/shared_dir/adp-step5-prep-20261201/parameters)

| 파라미터 | P1 BASE | P2 OFF | P2 Y |
|---|---:|---:|---:|
| grp_plan, grp_clearance | 1, 1 | 1, 1 | 1, 1 |
| grp_merge, grp_ramp_k, margin_squeeze | 미선언 | 0, 0, 0 | 1, 1, 1 |
| grp_pair_w | 미선언 | 0.0 | 0.0 |
| squeeze_floor_d, squeeze_slack | 미선언 | 0.10, 0.04 | 0.05, 0.04 |
| grp_cl_w, grp_c_min, bounds_margin | 1000.0, 0.10, 0.25 | 동일 | 50.0, 0.05, 0.08 |
| samples, horizon, control_rate, planner seed | 1024, 30, 40.0, 2026 | 동일 | 동일 |

나머지 BASE 항목은 세 군 공통이다. grp_clip은 기본 0을 유지한다. Y+clip(2, margin 0.05)은 별도 선택 실험이며 기본 매트릭스에는 없다. P1↔P2 OFF는 같은 BASE에서 이식·결선 차이를 본다. P2 OFF↔Y는 신규 기능과 기존 세 값의 **묶음 효과**다. 단일 기능의 인과 효과는 이 비교로 분해할 수 없다. [P1 BASE](configs/p1_base.yaml) · [P2 OFF](configs/p2_off.yaml) · [P2 Y](configs/p2_y.yaml)

## 7–8. 통제 변수와 비교 매트릭스

- **예비**. 동일 공개 seed 2026·장애물 1·배율 0.7에서 군별 1회, 30초/1랩 상한을 제안한다. 맵 활성, PF 수렴, noisy odom/IMU, waypoint·raw/tracked, 단일 /drive, 배치·로그·정상 종료를 점검한다. 예비 성적은 따로 보존한다.
- **정식 비교 계획**. 배율 0.7·0.8 × 개발 seed 2026·2028·2030·2031 × 장애물 1·3·5 × 3반복 × 3군 = **216회, 군당 72회**. 각 조건의 3반복에서 매 군이 각각 첫째·둘째·셋째로 한 번씩 나오며 인접 조건은 진행 방향이 반대다. 회당 최대 180초 또는 10랩. 이 매트릭스는 개발 비교용이다. 최종 공개되지 않은 seed는 별도이며 제출 설정은 장애물 수 전체에 하나로 고정한다. 최종 배율 결정은 보류했다. [순서·반복·seed 전체 표](configs/matrix.csv)
- **통제**. arm 쌍마다 map/waypoints, spawner 설정·버전, 최초 포즈·방향·PF 초기화 기준, pose_source, 센서 입력·노이즈 모델과 가능한 경우 그 난수열, 속도 배율·raw/tracking·스레드 수·CPU 부하·컨테이너를 고정한다. 각 trial은 새 프로세스·새 출력 경로에서 그룹 기억·planner RNG를 초기화한다. obstacle seed만 같다고 PF/센서 노이즈까지 같은 것으로 처리할 수 없다. 실제 노이즈 seed를 고정할 수 없으면 그 제약과 반복 간 분산을 명시한다. 후진 명령은 위반으로 기록한다. 주행 중 초기 pose 재전송·GT pose/장애물의 제어 전달을 금지한다.
- **배치 실측 범위**. 설치된 race_manager의 Track, generate_candidates, parse_recipe, draw와 실제 YAML을 사용해 차량 없이 계산했다. 후보 **7,564개**. spawner의 seed별 Random, recipe 선택, 첫 배치(lap 0), 랩마다 다시 뽑는 호출 순서를 적용했다. 120개 배치 중 recipe 완화 46건, 요청 개수 미달 5건이다. 모두 5개 요청 → 4개 배치였다. **2026의 lap 2·4, 2030의 lap 1, 2031의 lap 6·9**다. 동일 지도라도 seed와 요청 수만으로 모든 랩에 5개가 존재했다는 결론을 내릴 수 없다. live race.log의 후보 ID, 순서, 실제 수를 해당 행과 대조하고 부족한 랩을 표시한다. seed 바꿔치기나 실패 run 삭제는 하지 않는다. [실제 함수로 산출한 배치표](configs/placement-schedule.csv)
- **점수·실패 분모**. 시도 수, 시작 성공 수, 각 종료 이유를 군별로 보고한다. base/map/PF/배치 실패는 setup, 프로세스 종료·첫 /drive 없음은 node start, 출발 뒤 정지·충돌·노드 종료·발행 소실은 주행 결과로 기록한다. 모든 시도의 manifest·stderr를 남긴다. 스코어러 파일이 없으면 결측 사유를 붙인다. 0랩은 0랩, 유효 랩이 없을 때 best는 null이다. 랩 시간 분포의 분모는 유효 랩 수, 성공률의 분모는 전체 시도 수를 함께 표시한다. 성능 수치는 수집된 모든 콜백을 사용하고 0표본 실패도 별도 집계한다.
- **측정 파일**. `race_result_*.json`, `score.json`에 개별 랩, 첫 충돌 전 연속 무충돌 랩과 그 안의 best, 전체 clean best, 벽/장애물 접촉이 남는다. `run.json`에는 감독 시작·첫 명령 수신·종료 시각 및 종료 사유, `controller/events.csv`에는 drive·odom 속도·raw/tracked 수·scorer 접촉이 남는다. `trial-summary.json`은 실제 배치 수, 음속 명령 수, EKF |vx|<0.1 m/s가 5초 이상인 구간과 지속시간을 집계한다. 0.5초 넘는 관측 단절은 구간을 끊는다. 접촉 및 접촉 뒤 정지는 별도 관측량이다. 첫 /drive 수신부터 종료까지는 명령 관측 구간이며 실제 이동 시작/종료는 odom 이력으로 판독한다. shield의 상승 횟수·누적시간, escape 진입은 B의 분기 로그를 인수하기 전까지 null이다. 단순 stop이나 저속 값을 shield로 산입하지 않는다.

## 9. ROS 전체 콜백 성능 측정 설계

현재 B는 single-threaded executor와 40 Hz wall timer를 사용한다. `ControlCore::waypoints → make_planner(...,seed)`에서 실제 planner를 생성하고 replay NoiseSource를 주입하지 않는다. 세 군의 K=1024/T=30, 모델 substeps=2, planner seed=2026을 확인했다. 제어 계산은 해당 구현의 운영 RNG를 사용하며 Python/C++의 같은 정수 seed가 같은 난수열을 보장하지 않는다. Python까지 성능 기준으로 포함할 때는 동일 BASE·map·PF·부하·K/T, 동일한 발행 경계에서 별도 군으로 기록한다.

| 구간 | 현재 가능한 관찰 | 다음 결선에 필요한 경계 |
|---|---|---|
| control 진입 → /drive publish | 기존 profile.csv의 callback_ms는 timer 진입부터 publish **후** core.published까지. 파일 쓰기 전이며 무명령 return은 빠진다. | B가 callback ID·시작·실제 publish 호출 경계 및 종료/skip을 같은 steady ns로 기록 |
| 메시지 대기와 전체 지연 | 외부 관찰자가 받은 시점은 DDS 수신 지연을 포함. ROS header는 steady와 다른 시계일 수 있다. | 입력 종류/sequence, 준비·수신·take 및 소비한 표본을 연결. ready→cb, cb→publish, input ingress→publish를 분리. DDS ready가 불가하면 take 기준이라고 표시 |
| 실제 주기·발행 간격 | 기존 CSV의 t는 기본 스트림 정밀도로 반올림된 초. recorder는 monotonic ns 수신 간격을 보존 | 발행자 cb_start 간격 및 publish 간격을 ns로 기록. 발행률=(N−1)/(마지막−처음). 수신률과 따로 보고 |
| RawConfirm·merge / 상태 예측 / GroupPlanner / MPPI step | B의 benchmark_modules는 0·1·3·5개, 100 warmup + 2,000회 µs짜리 독립 raw/merge/cond/escape 벤치. A의 profile은 prepare/sample/rollout/cost/update/final/total ms | raw callback의 입력 폭/횟수, predict, GroupPlanner plan/evaluate, step 및 후처리·분기별 span을 callback ID로 묶기 |
| 비용·gaps·TTC·최종 shield | A의 과거 split이 후보 비용·gaps·TTC 등에 세부 span 제공. 기존 node trace는 steer/speed/stop/callback_ms만 제공 | 후보 [K,T]와 최종 [1,T]의 평가/쉴드, 후처리를 분리. 중첩 span과 여러 회 누적 span은 합산 시 이중 계산 주의 |
| 메모리 | 신규 감독 도구가 실제 노드 PID의 /proc/status VmHWM을 약 250 ms마다 읽어 마지막 관측 high-water mark(KiB)를 남긴다. 짧은 종료 직전의 마지막 증가를 놓칠 수 있음 | PID/수명·RSS 기준 명시. 필요 시 process exit rusage로 보완하고 cgroup 전체 RSS는 별도 기록 |

**분석 규칙.** 초기화 시간(launch→첫 /drive 수신), 첫 100개 발행 콜백 warmup, 이후 steady, 전체를 각각 보존한다. 프로파일 누락·미발행 콜백은 B의 별도 카운터가 필요하다. 각 run마다 nearest-rank p50/p95/p99/max, >25 ms 횟수·비율·최장 연속 횟수, 실제 발행률, peak RSS를 낸다. 시간축에서 과부하나 초기 꼬리를 버리지 않고 run 경계를 넘겨 연속 초과를 세지 않는다. 단계별 시간과 전체 지연의 분모를 각각 표시한다. 단위는 원시 ns, 보고 ms다. 같은 공개 seed·배치·부하에서 계측 off/on을 AB/BA 순서로 반복해 외부 관찰된 주기·완주/드롭·RSS 변화량도 보고한다. 출력 파일 I/O와 recorder 자체 부하도 포함해 기록한다. 공통 시계가 없는 센서 header를 steady ns와 직접 빼지 않는다.

`python3 -B "$K/timing.py" "$OUT/controller/profile.csv"`와 `python3 -B "$K/timing.py" "$OUT/controller/events.csv"`로 현재 가능한 구간과 수신률을 집계한다. 향후 B가 `cb_start_ns,drive_publish_ns,ready_ns,sensor_ingress_ns`를 같은 콜백 행에 내보내면 같은 도구로 분리 집계된다. 과거 Step 4 OFF smoke의 callback.csv 161행으로 기존 형식 판독을 확인했다. 이번에 Berlin 성능 수치를 측정하지 않았다.

## 10. 기존 gaps 성능 요약 복원

`/tmp/adp-gaps-Bp8axN/run.sh`, plain.cpp, split.cpp, 보존 callbacks.csv 24개와 spans.csv 12개를 확인했다. 각 trial의 rep/obs/순서/warmup·span 행 대응을 검증했다. 원시 steady ns를 ms로 변환했고 선행 도구 `/tmp/adp-rng-uV0e2W/summarize.py`와 A 인수인계 17절의 nearest-rank 방식을 적용했다. plain은 trial당 100 warmup+1,000회, split은 100+400회다. rep별로 나눴다. split span의 분모는 **한 콜백에 누적된 시간**이다. 누락된 옛 파일의 열 순서·반올림 및 rep 간 최종 집계 서식까지 복원되었다는 근거는 없다. [132개 집계 행](gaps/summary.csv) · [원시 36파일 SHA-256](gaps/raw.sha256)

| 장애물 | plain p99 base → new, rep 1 / rep 2 (ms) | >25 ms base → new (각 1,000회) |
|---:|---|---|
| 0 | 16.600 → 21.748 / 9.156 → 9.976 | 1 → 4 / 0 → 0 |
| 3 | 52.753 → 18.812 / 25.413 → 22.967 | 93 → 0 / 14 → 5 |
| 5 | 31.268 → 29.208 / 32.408 → 24.631 | 614 → 22 / 672 → 9 |

장애물 3·5개에서는 두 반복 모두 초과가 줄었다. A 인수인계 17절은 해당 최적화와 분리된 기존 **fixed-noise·replay 90회**의 p99 24.445 ms 및 0/90을 적고 있다. 이를 이번 복원 데이터와 같은 실험으로 수치 대입할 수 없다. 인수인계에는 gaps 원본 summary의 각 rep 수치가 없어 CSV와의 과거 행별 일치는 미확인이다. ROS deadline 달성 판정도 보류한다.

## 11–12. B 인수 요청 및 착수 판정

| 항목 | 판정 | 근거 / 남은 일 |
|---|---|---|
| Berlin 실자료·A TrackGeometry·설정 | READY | 지도 판독, 두 A 결선 기하, 세 군 ROS 실제 타입·값 확인 |
| 비교 매트릭스·배치표·평가 도구 | READY (예비 실행 준비) | 독립 재현 및 입력 부재 검사. 전체 런처 종료·기록은 예비에서 확인 |
| 외부 merge 원본 동등성 | BLOCKED (별도 skip) | 역사 패키지 제공 필요. Berlin 기하 결과와 독립 |
| 센서·GT·출발 조건 | BLOCKED (정식) | 평가장 map 지문, 허용 noisy IMU/odom의 설정·seed와 토픽 경로, PF 수렴·출발 조건 확인 |
| 전체 ROS 성능 | 부분 준비 | 현재 profile/수신 간격 집계 가능. 실제 publish/대기·모듈별 span, 미발행·shield/escape 관찰은 PENDING |
| Berlin 실제 주행·운영 승인 | BLOCKED | B 인수 커밋, 전체 노드 차등, 실제 ROS H3 정지 명령, reset·escape 경계, 장시간 센서 부하 증거 대기 |

**성호님께 요청할 사항.** 인수용 B 전체 SHA와 대응 A, 정상/비정상 입력 전체 노드 차등, H3 정지 실제 /drive 발행 및 재시작 조건, reset·escape 경계와 장시간 부하 로그를 공유해 주세요. 성능 결과에는 callback ID·monotonic ns·미발행 사유, 입력 age, raw/예측/그룹/MPPI/후처리 span, 실제 shield·escape 플래그가 필요합니다. 시험 담당자와 noisy odom/IMU 연결 및 배치 수 미달 랩의 채점 처리도 합의해 주세요. 인수 후 별도 신규 install에 최종 A/B를 결선하고, 변경 범위에 맞는 OFF·노드 회귀, 이 키트의 파라미터 조회와 예비 3군을 통과한 뒤 정식 비교를 시작합니다.

## 13–14. 파일 인벤토리와 재현

| 신규 파일 (모두 이 디렉터리) | 용도 |
|---|---|
| REPORT.md, evidence.sha256 | 결과와 선택 증거 지문 |
| geometry.py, geometry.cpp, geometry-results.json | 실제 트랙 차등 observer, 필드별 수치 |
| prepare_view.sh, setup_paths.sh, check_map.py | 기존 패키지/지도 연결, wire reader·scorer reader 판독 |
| prepare_configs.py, parameter_table.py, inspect_params.py | 비교 YAML/순서 생성, ROS 서비스·Python 대응 |
| configs/p1_base.yaml, configs/p2_off.yaml, configs/p2_y.yaml, configs/parameters.csv, configs/matrix.csv | 적용값과 비교 매트릭스 |
| placements.py, configs/placement-schedule.csv | 고정 spawner 설정에서의 lap별 실제 배치 수·후보 ID |
| cpp_eval_launch.xml, run_trial.sh, pf_start.py, watch_trial.py, trial_summary.py | C++/인식 결선, 예비·정식 감독, 출발 전 PF 검사, 주행 결과 추출 |
| timing.py, restore_gaps.py, gaps/summary.csv, gaps/raw.sha256 | 기존/예정 성능 로그 분석 및 과거 자료 복원 |
| recheck.sh | 실주행 없이 별도 경로에서 준비 결과 재현 |

WSL에서 Windows 원본과 공유 사본의 4개 SHA를 대조할 수 있다. 컨테이너의 기준 증거는 `$D`다. raw 자료, build/install, queries/전체 C++ payload 및 서비스 응답은 shared에 있다. `$D/placements.csv`는 개수 미달에서 멈춘 최초 점검의 부분 출력이며 완전한 120행은 `placement-schedule.csv`다. `/tmp/adp-{off-eNM27s,phase2verify-Fvn0se,gaps-Bp8axN}`, Step 4 evidence, 기존 worktree와 사용자 미추적 문서는 보존했다. 기존 추적 파일의 변경과 Git staging·commit·push는 없다.

```bash
# 기존 map view와 네 worktree/두 결선 라이브러리 및 ROS install이 있는 컨테이너
K=/home/misys/ADP/step5-prep-20261201
D=/home/misys/shared_dir/adp-step5-prep-20261201
J=/home/misys/shared_dir/adp-joint-20261201
# 새 출력 전용. domains 85–89가 비어 있을 때 사용
bash "$K/recheck.sh" "$D/recheck-$(date +%Y%m%d-%H%M%S)"
(cd "$D" && sha256sum -c "$K/evidence.sha256")
(cd /tmp/adp-gaps-Bp8axN && sha256sum -c "$K/gaps/raw.sha256")
```

Phase 1 ROS install을 별도로 다시 생성할 때의 명령은 아래와 같다. 이때 준비 셸은 base ROS 두 overlay를 source하고 기존 Step 5 install을 source하기 전에 시작한다. 새 install로 시험하려면 해당 셸에서 신규 local_setup.bash를 마지막에 적용한다. 원래 빌드 명령·소스 경로는 `$D/colcon-log/latest_build/adp_mppi_racer/command.log`, `$D/build1/adp_mppi_racer/CMakeCache.txt`에 남아 있다.

```bash
source /opt/ros/humble/setup.bash
source /home/misys/f1tenth_ws/install/setup.bash
source /home/misys/forza_ws/race_stack/install/setup.bash
T=$(mktemp -d /home/misys/shared_dir/adp-step5-build-XXXXXX)
J=/home/misys/shared_dir/adp-joint-20261201
colcon --log-base "$T/log" build --base-paths "$J/b1/c++2/ros/adp_mppi_racer" \
  --build-base "$T/build" --install-base "$T/install" --cmake-args \
  -DADP_A_SOURCE="$J/a1/c++1/cpp" -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_CXX_STANDARD=17 '-DCMAKE_CXX_FLAGS_RELEASE=-O3 -DNDEBUG -fno-fast-math -ffp-contract=off' \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

**재현 확인 결과.** 위 오프라인 절차를 `$D/reproduction1`에서 다시 실행했다. 두 C++ 전체 출력·queries·필드별 결과, 실제 노드 서비스 응답 5개, 비교군 YAML·파라미터 표·매트릭스, 120개 배치, 복원 CSV·36개 원시 지문, 지도 판독 및 세 launch 인자 목록이 최초 결과와 바이트 단위로 일치했다. 미입력 도메인에서 감독 도구는 `setup_error`와 `launch_ns=null`을 남겼다. 별도 소형 입력으로 정지 구간, 음수 속도 명령, 배치 미달 집계도 확인했다. WSL 원본 4개와 공유 사본이 일치하며 보존 증거 23개 및 gaps 입력 36개의 SHA 목록을 검사했다. [오프라인 재현 디렉터리](/home/leejuwhan/shared_dir/adp-step5-prep-20261201/reproduction1) · [지문 목록](evidence.sha256)
