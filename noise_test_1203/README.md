# 센서 노이즈 내성 시험용 묶음 (2026-12-03)

우리가 지금 시뮬 시험에 쓰는 코드, 설정, 하니스를 그대로 모은 것이다. Gym과 race manager 코드는 수정하지 않는다.

## 맡은 일
IMU와 Odom 센서 노이즈를 넣었을 때 주행이 어느 정도까지 버티는지 확인한다.

## 구성
| 폴더 | 내용 |
|---|---|
| `src/c++1`, `src/c++2` | 시험에 실제로 빌드한 MPPI·계획기·ROS 노드 소스 (팀 브랜치보다 최신) |
| `config/setting_c.yaml` | 현재 기준 설정. `bounds_margin`이 두 번 적혀 있고 뒤 값 0.08이 적용된다. 마지막 줄 `gap_close: 0.05`는 12/3에 추가한 틈 닫기다 |
| `GUIDE.md` | 12/3 갱신 내용과 진행 순서, 참고할 파일 목록. **먼저 읽는다** |
| `sim/` | 시험 하니스, MPPI launch, 속도 스케일러, 기록 도구 |
| `gt/speed_estimator.py` | 지금 컨테이너에 적용된 속도 추정기 (PF 보정 포함) |
| `../jang_work_20261201/gt_removal_patches/` | GT 제거 패치(감지, EKF 설정, launch). 이미 이 브랜치에 있다 |

## 1. 준비 (팀 컨테이너, 사용자 misys)
1. GT 제거 상태로 만든다. `jang_work_20261201/gt_removal_patches/`의 `perception_cpp`, `state_estimation` 파일을 `/home/misys/forza_ws/race_stack`의 같은 위치에 덮어쓴다. **`speed_estimator.py`만은 이 폴더의 `gt/speed_estimator.py`를 쓴다.** 이전 사본은 PF 보정이 없는 옛 판이다. 덮어쓰기 전에 원본을 백업한다. 덮어쓴 뒤 `race_stack`에서 `colcon build --packages-select perception_cpp state_estimation`으로 다시 빌드한다. **이 1번 절차는 GT 제거가 이미 적용된 우리 컨테이너에서 작업해서, 깨끗한 이미지에서는 따라 해 보지 못했다.** 막히면 알려 주기 바란다.
2. 이 폴더를 컨테이너에 복사하고 `bash install.sh`를 실행한다.

## 2. 먼저 노이즈 없이 확인
```bash
bash run.sh /tmp/noise/base_a 2030 1 3 0
```
장애물 없이 3랩이다. 12/3에 이 묶음 그대로 빌드해 돌린 결과는 11.53 / 11.58 / 11.54초, 충돌 0이었다. 결과는 결과폴더의 `race_result_*.json`, `trace.csv`, `bag/`에 있다. 크게 다르면 시험을 시작하지 말고 알려 주기 바란다.

장애물 시험은 예를 들어 `bash run.sh /tmp/noise/o3_a 2030 1` (장애물 3개, 10랩).

## 3. 노이즈를 넣을 곳
| 입력 | 쓰는 곳 | 비고 |
|---|---|---|
| `/vesc/sensors/imu/raw` (yaw rate) | EKF `imu0` | 1순위 |
| `/drive` → `speed_estimator` → `/estimated_speed/odom` | EKF `odom0` | 속도는 명령 모델 + PF 보정이라 센서 Odom을 쓰지 않는다 |
| `/scan` | PF, 감지 | 시간이 남으면 |

중계 노드로 노이즈를 더해 다시 발행하고 EKF 설정이 그 토픽을 보게 하는 방식을 권한다. 주행 중 Odom 계열 토픽을 아직 구독하는 노드가 있는지도 확인해 주기 바란다.

## 4. 판정할 때 주의
- 노이즈 단계는 시험 전에 정하고, 결과를 보고 바꾸지 않는다.
- **한 번 돌린 결과로 판정하지 않는다.** 노이즈가 없어도 같은 장애물 seed에서 MPPI seed만 바꾸면 결과가 갈린다(8판 중 3판 충돌, 1판 정체를 본 적이 있다). 조건마다 MPPI seed를 5개 이상 돌려 비교한다.
- GT 토픽은 오차를 계산하는 분석에만 쓴다. 주행에는 쓰지 않는다.
- 한 판이 끝나면 남은 ROS 프로세스와 `/dev/shm` 찌꺼기가 없는지 확인한다. 남아 있으면 다음 판이 멈출 수 있다.

## 5. 돌려줄 것
노이즈 단계별 위치·속도 오차, 완주 랩, 충돌 랩, 판 수. 어느 단계부터 나빠지는지와 의심 원인. 제어기 수정은 상의한 뒤에 한다.
