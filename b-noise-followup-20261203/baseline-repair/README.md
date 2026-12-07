# Berlin 기준 주행 복구 결과와 재현 방법

PF 입자 수3000→1000(rm 유지) 및 매 판 전용 컨테이너 전체 재기동 조건에서 MPPI seed1/1/2/3 **4판 연속3랩 무충돌**을 확인했다. 새 컨테이너의 no-relay 완주는 별도 시험이다. zero relay는 **1/2판 성공**이며 첫 실패를 보존했다.

- [상세 결과·한계](BASELINE_REPAIR_REPORT.md)
- [전체30개 시도와 순서](experiment_results.json): 완주7·충돌22·준비실패1. 서로 다른 진단 조건이므로 통합 성공률로 해석하지 않는다. 추가 시험 전 시작 실패는 별도 기록했다.
- [성공6판 상세 진단](verified_metrics.json) / [실제 설정](recovery_config.json)
- [원본·최종 지문과 외부 의존성](environment_manifest.json) / [검증 기록](VALIDATION.md)

4연속은 전체 순서23~26이다. 새 컨테이너 zero relay 실패27, no-relay 성공28, zero relay 성공29, 원래3000입자 대조 실패30이다. 3랩을 완료하고 곧 충돌한4번 시험은 실패다. PF 난수 seed는 고정·기록하지 않았다. 기록된 MPPI seed와 동일하다고 가정하지 않는다.

완료된 범위는 특정 로컬 환경의 반복 완주·새 컨테이너 재현이다. 일시 stop=1/속도0 명령, 시계 역행, 12.9~13.3초의 느린 랩이 남아 있다. PF 위치 RMSE 잠정목표 .1m도 미달이다. 단일 근본 원인, PF1000과 restart 각각의 인과 효과, 장애물 안정성과 노이즈 내성은 미확정이다. 팀 공식 설정 채택·A/B 운영 결선·25판 재개·최종 Berlin 평가는 승인되지 않았다. 기존 gate.json의 baseline_smoke_passed=false, duplicate_matrix_authorized=false를 유지한다.

## 공개 범위 및 필요한 입력

이 폴더에는 수업 PF 소스, 전체 race_stack, 원시 bag/CSV, 영상, 빌드 바이너리, 비공개 패치를 넣지 않았다. **이 폴더만 clone해서는 주행할 수 없다.** 다음을 팀의 허가된 경로로 제공받고 manifest와 지문을 대조해야 한다. 다른 이미지에 임의 적용하지 않는다.

1. 로컬 Docker snapshot 이미지 ID `sha256:fcb5c931246928a30ef3a70a2a6f5dbaa53acd6ec8d199513033320b2b2ca96d`. 공개 registry 주소가 아니다. `REPAIR_IMAGE`는 동일 ID를 가리키는 로컬 태그로 설정할 수 있다.
2. 고정 kit `251497251b65fee4d574e0648843b61eba2877a6`의 별도 checkout. 운영 worktree를 checkout/reset하지 않는다. 다른 경로에 detached worktree를 만드는 예: `git worktree add --detach "$KIT_DIR" 251497251b65fee4d574e0648843b61eba2877a6`.
3. 허가된 로컬 복구 묶음 `REPAIR_BUNDLE`. 필요한 상대 파일과 SHA256은 environment_manifest.json의 private_inputs_sha256에 있다. `successful_config/runtime-files.tar.gz`, runtime-manifest.json, protected_files_comparison.json 및 명시된 tools/*.py·sh가 필요하다. 이 비공개 입력은 공개 저장소에 추가하지 않는다.
4. Linux/WSL의 bash, Python3, git, Docker. 컨테이너는 ROS Humble, numpy, PyYAML, range_libc, 기존 GT 제거 설치본 및 `/tmp/noise_ws/install` overlay를 포함해야 한다. `/tmp/codex_cpp_launch.xml`, `/tmp/codex_speed_scaler`, EV2 harness도 이미지/복원 파일에 포함된 버전이어야 한다.

기존 GT 제거 패치가 적용된 이미지가 전제다. 키트의 `jang_work_20261201/gt_removal_patches/`와 기존 [SENSOR_PATH_AUDIT](../SENSOR_PATH_AUDIT.md)를 확인한다. EKF는 모델 속도+IMU yaw-rate, PF는 EKF odom+scan을 입력으로 사용한다. **출발 전 초기 수렴 검사에는 GT를 사용한다.** 주행 중 GT는 계측·채점용이며 제어 입력은 아니다.

## 다른 PC에서 실행

변수는 각 PC의 허가된 파일 경로로 지정한다. OUTPUT_ROOT는 공식 저장소 및 원본 REPAIR_BUNDLE 밖의 **별도 폴더**다. 기존 묶음을 수정하지 않도록 필요한 입력만 OUTPUT_ROOT로 복사한다.

```bash
export KIT_DIR=/absolute/path/to/fixed-kit-checkout
export REPAIR_BUNDLE=/absolute/path/to/authorized-private-repair-bundle
export OUTPUT_ROOT=/absolute/path/to/new-local-reproduction
export REPAIR_CONTAINER=adp-baseline-repair-public
# 선택: 동일 이미지 ID의 로컬 태그
# export REPAIR_IMAGE=authorized-local-image:tag

bash reproduce.sh smoke-seed1 --seed 1 --check-only
bash reproduce.sh smoke-seed1 --seed 1
bash reproduce.sh smoke-seed1-repeat --seed 1
bash reproduce.sh smoke-seed2 --seed 2
bash reproduce.sh smoke-seed3 --seed 3
bash reproduce.sh smoke-zero-relay --seed 1 --relay
```

`--check-only`는 지문·이미지·kit SHA·출력 경로·기존 컨테이너 소유권을 검사하며 컨테이너 생성/재기동·주행을 하지 않는다. 스크립트는 공개 폴더 전용 label이 있는 컨테이너만 재사용한다. 원래 adp-b-noise-20261203/adp-cpp2-dev와 다른 팀원의 컨테이너는 대상으로 삼지 않는다. 한 번에 한 판만 실행한다. 기존 run ID는 덮어쓰지 않는다. 실패 주행은 exit2 및 원시 증거를 남긴다. 준비/지문/파라미터 오류도 실패 종료하므로 이를 무충돌 성공으로 해석하지 않는다.

매 판: 전용 컨테이너 전체 restart → 저장된 런타임 복원 및 보호파일 지문확인 → PF source/install 설정을1000/rm으로 확인 → 고정 kit의 3랩/장애물0/배율.7/설정C 실행 → 실제 파라미터와 채점 결과 검사. 컨테이너 내부의 고정 경로는 검증된 이미지 ABI이며 호스트 개인 경로가 아니다.

전체 restart는 그 컨테이너의 Gym/PF/EKF/MPPI/relay·DDS 프로세스 및 daemon을 종료하고 새 프로세스를 띄운다. 호스트 시간이나 WSL을 변경하지 않는다. ROS_DOMAIN_ID=37, ROS_LOCALHOST_ONLY=1, OPENBLAS_NUM_THREADS=1; native clock 사용, preload 없음. bridge network/private IPC/shm1GB이고 CPU/메모리 제한·실시간 우선순위는 추가하지 않는다.

초기 pose=(.465,.303,-.194), 전송 후1초 대기, 위치오차≤.1m/yaw오차≤.05rad가2초 유지, 재전송 최대4회라는 기존 EV2 절차를 그대로 쓴다. 원본 PF 구현·분산(.02,.01,.10)·angle_step9·variant2·EKF50Hz·speed_estimator는 유지한다. angle_step은 원본/성공 YAML 해시로 검증했고 과거 런타임 parameter snapshot에는 해당 필드가 없다. 런타임 max_particles/range_method/분산은 snapshot에서 직접 확인했다.

성공 기록에는 Perception의 진단 카운터 재빌드가 포함되어 있다. 원본 대비 지문은 manifest에 공개했지만 소스/바이너리는 허가된 묶음에서 제공받는다. RViz launch는 남아 있으나 display 실패로 종료됐고, rosbag/trace/CPU logger/신호 recorder는 사용했다. 이를 무계측 운영 환경과 동일하다고 가정하지 않는다.

## 출력과 원래 설정 복원

출력은 `$OUTPUT_ROOT/experiments/<ID>/`(run.json, race_result JSON, bag, trace, 로그), `<ID>-monitor/`(파라미터, graph, signal, CPU, relay 통계), `<ID>-summary.json`에 저장된다. 공식 gate는 읽거나 변경하지 않는다. raw 파일을 Git에 추가하지 않는다.

```bash
# 진행 중인 시험이 없을 때 전용 컨테이너의 PF3000 및 원본 EKF 입력 복원
bash reproduce.sh --restore-original
```

이는 PF source/install YAML의 max_particles를3000으로 되돌리고 EKF 원본 IMU topic을 복원한다. 진단 카운터 바이너리까지 원본으로 되돌리는 명령은 아니다. 완전 원본은 허가된 원본 snapshot으로 별도 컨테이너를 생성해야 한다. 다음 정상 재현 실행은 다시 저장된 성공 파일을 복원한다.

이 공개용 wrapper는 원래 로컬 실행기의 환경 변수·지문/경계 검사 보강판이다. 이번 정리 작업에서는 shell/Python 문법, 입력 preflight, 별도 임시 컨테이너에서 PF 설정 apply/restore만 검사했다. 공개 wrapper로 대규모 실주행을 다시 하지 않았으며, 실제 완주 증거는 이전 로컬 실행기·저장 파일의 결과다.

## 공유

[GitHub 상세 보고서](https://github.com/juwjang/ADP/blob/주성호/b-noise-followup-20261203/baseline-repair/BASELINE_REPAIR_REPORT.md)와 [재현 안내](https://github.com/juwjang/ADP/blob/주성호/b-noise-followup-20261203/baseline-repair/README.md)를 공유한다. 외부 팀원에게 WSL 링크만 전달하지 않는다.


## Zero relay 후속 검증 (2026-12-07)

[신규 실제 검증 결과](../ZERO_RELAY_VALIDATION.md): 7회 시도·6회 출발, no-relay3/3 완주, zero-relay2/3 완주로 3연속 기준 미통과. 준비 실패1회와 벽충돌1회를 보존했다. 공개 wrapper를 실제 주행에 사용했고, 시간 역행→ROS timer 공백→pose-stale 정지를 별도 진단으로 확인했다. 근본 충돌 원인·호스트 시간 공급 주체는 미확정이며 노이즈 본시험0회, 기존 gate 유지.
