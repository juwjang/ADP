# ST82 final_demo 설치·실행 확인

**설치 성공(종료 코드 0), 장애물 3개 10랩 무충돌 목표 달성.**

## 설치 출발 상태

- 제출 기준 `160c1f675e47d241b85d19276d92099d3564a0c2`. `misys:forza_full` 이미지 ID `sha256:e59f36ceb44b61eb8ca81d164a518b5466ffbfb43c8290ac0679c870a36520cc`에서 새 `adp-st82-clean-install-b` 컨테이너를 만들었다. 측정 컨테이너와 별도이며 이전 빌드 컨테이너를 재사용하지 않았다.
- 이미지의 race_stack은 `bfba899165e4de371ac4014cad52add06f27559d`였다. 배포 이미지 자체에 `.install_utils/post_create_command.sh`, `stack_master/config/controller_enabled.yaml`의 Git 변경과 기존 ROS overlay가 있었다. 컨테이너 생성 시 `/home/misys/ADP`, `adp_ws`, `run_final_demo.sh`와 race_stack의 Berlin 맵은 없었다.
- LG 16Z90S-H.ADB9U1, Core Ultra 7 155H, WSL2 2.7.14.0의 Ubuntu 24.04.5 호스트, Docker 29.1.3, 컨테이너 Ubuntu 22.04.4/ROS Humble/G++ 9.5.0. 설치는 이미지 기본 사용자 misys로 실행했다.

## 설치 결과

| 단계 | 확인 |
| --- | --- |
| 공식 설치 명령 | `bash /tmp/install_final_demo.sh` |
| 코드 소스 | online fetch, `4cb05186762f478f3bab312f1db52fdd65588373`, `/home/misys/ADP` |
| 패치 | 6개 적용 |
| Berlin | 지도 복사 및 `berlin.yaml`과 `global_waypoints.json` 확인 |
| race_stack Release | perception, perception_cpp, state_estimation, particle_filter, frenet_odom_republisher, speed_scaler 빌드 완료 |
| Gym 캐시 | `numba warm-up done` |
| ST82 A/B Release | `ADP_A_SOURCE=/home/misys/ADP/c++1/cpp`, adp_mppi_racer 빌드 완료 |
| 실행 파일 | `/home/misys/run_final_demo.sh`, MPPI 실행 바이너리, 맵, ST82 YAML, 레이스라인 확인 |
| overlay | `/opt/ros/humble` → `/home/misys/forza_ws/race_stack/install` → `/home/misys/adp_ws/install` |
| 설치 종료 / 로그 SHA256 | 0 / `f7e70ab2271fa7d7e68659e2a9280cb4677f61330c62ba24ebe51ea7f5cd5d13` |

적용된 패치는 `01_detect_pf_tf.diff`, `02_state_estimation_gt_free.diff`, `03_particle_filter_odom.diff`, `04_tracking_lap_memory.diff`, `05_frenet_pose_lead.diff`, `06_speed_scaler_copy.diff`다. Gym 및 race_manager 소스와 race_manager 설치 파일은 설치 전후의 SHA256 목록이 일치했다. 이 대조에서 생성되는 Python/numba 캐시는 제외했다. perception_cpp 빌드는 미사용 변수 경고를 남겼다.

바이너리 SHA256은 `2096441f367433fccc6040fe8933e5ec93b89b3b5dac50013543ed7cbfe8b074`, ST82 YAML은 `b7e42e756e84fd169536d587925e93fd2a6ade61eb51f11742b92329405bcdce`, 설치된 실행 스크립트는 `e7a5651ee081d0ff4e530226444f2188ac4d23f27acae643484385ebf5db6ead`이다.

## 별도 장애물 3개 실행

- 실제 실행은 `bash /home/misys/run_final_demo.sh 3 -1 --no-rviz`였다. Berlin map server lifecycle 상태 `active`. 시작 위치는 bridge의 시뮬레이터 설정에서 읽었고, PF 수렴은 `INIT_OK attempt=1 err=0.016 m 0.001 rad`로 확인했다.
- race_manager 배치 로그의 실제 장애물 수는 3개였다. Perception 및 ST82 MPPI가 기동했다. YAML 기준 파라미터 107/107개 일치. K1024, T30, dt 0.05초, 40 Hz, 속도 배율 1.0을 실행 중 확인했다.
- /drive 발행자는 /mppi_racer, 직접 수신한 양의 속도 명령은 56건이다. PF·EKF·Perception·MPPI는 GT 입력 없이 연결했고 /scorer는 채점에 /car_state/odom_GT를 사용했다.
- **완료 10랩, 충돌 0건(장애물 0, 벽 0), best lap 10.3초.** 기동부터 정지 요청까지 138.59초, 채점 랩 합계 109.409초. 종료 조건은 10랩 도달이었다.
- profile 4379행, trace 4379행. 두 CSV의 행 순서와 계산 지연 값이 일치했다. trace ROS/system 시각 역행 3/3건, 최대 wall 역행 0.821초, profile steady 시각 역행 0건이었다.
- 공식 실행 스크립트에 SIGINT를 보내 종료 코드 0와 채점 JSON을 보존했다. 이 컨테이너의 데모 프로세스 그룹과 ROS CLI 데몬 정리를 확인했다. headless 상태의 race_manager GUI report는 화면이 없어 종료했으며 scorer와 배치는 계속 동작했다.

- `profile.csv` SHA256 `ae648c28ba56f0e611c5246af196d8d48e2aafccfb0b904b1ab94bfd5af79291`
- `trace.csv` SHA256 `fc47e2e29df8f26ec845e7d7bd76b707a68d0402b4af8c13b6a78403f62b9db4`
- `race_result_20261211_014648.json` SHA256 `cd675e73cd7b6817dfc4a332b4c024dae038c258a5d2aeb6f65133d419adb8fb`

## 담당과 재현

주성호 담당을 설치·실행 스크립트, 최종 MPPI launch 및 race_stack MPPI launch에 주석으로 표시했다. 두 shell shebang, XML 구문, 고정 ADP_COMMIT 및 운영 코드·설정의 동결을 확인했다.

```bash
# 호스트에서 새 테스트 컨테이너 생성
docker run -d --init --name adp-st82-clean-install-b   -e ROS_DOMAIN_ID=187 -e ROS_LOCALHOST_ONLY=1   --entrypoint sleep misys:forza_full infinity
docker cp final_demo/install_final_demo.sh adp-st82-clean-install-b:/tmp/install_final_demo.sh
docker exec -e CMAKE_BUILD_PARALLEL_LEVEL=2 -e MAKEFLAGS=-j2   adp-st82-clean-install-b bash /tmp/install_final_demo.sh
docker exec -it adp-st82-clean-install-b bash /home/misys/run_final_demo.sh 3 -1 --no-rviz
```

채점 JSON의 10랩 또는 첫 계측선 통과 후 180초에 종료했다. 설치·주행 원시 증거와 실행 보조 도구는 로컬 `ADP-st82-evidence/step3` 및 상위 디렉터리에 유지했다.
