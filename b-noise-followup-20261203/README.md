# B 센서 노이즈 시험 도구·진행 현황

2026-12-04 · **부분 완료: 무노이즈 주행 smoke 실패로 본시험 0/25, 실행 게이트 차단**

A-05 회신은 [A05_B_RESPONSE.md](../b-followup-20261202/A05_B_RESPONSE.md)에 별도 작성·push했다. 공동 확정 또는 운영 계측 구현 완료를 뜻하지 않는다.

- [시험 계획](NOISE_TEST_PLAN.md): 고정 SHA·조건·25개 ID·실행 순서·재개 조건.
- [센서 경로 감사](SENSOR_PATH_AUDIT.md): 실제 graph, deployed source, EKF 마스크, PF/TF 및 GT 구분.
- [시험 결과](NOISE_TEST_REPORT.md): 두 smoke 시도, relay 검증, 실제 차단 조건과 요청문.
- `trial_manifest.json` / `trial_manifest.sha256`: 본시험 시작 전 고정한 개발용 매트릭스.
- `gate.json` / `trial_status.json`: 현재 gate 및 미실행 ID. 실패한 gate를 우회하지 않는다.
- `smoke_summary.json`, `sensor_graph_summary.json`, `evidence_manifest.json`: 소형 증거와 원본 지문. 원본 bag/CSV와 지도는 Git에 넣지 않았다.

## 격리 환경

공식 B 소스와 adp-cpp2-dev는 수정하지 않았다. 시험용 detached worktree는 `.refs/noise-2514972`, SHA `251497251b65fee4d574e0648843b61eba2877a6`. 전용 컨테이너 `adp-b-noise-20261203`, 이미지 `misys:forza_full`의 실제 ID는 evidence_manifest.json에 고정했다. `/kit`은 worktree 읽기 전용, `/tools`는 이 디렉터리, `/evidence`는 호스트 `.refs/noise-evidence`다. 네트워크 bridge·private IPC로 다른 컨테이너 DDS/공유메모리와 분리했다. 시험 domain37, relay 단독73, 무입력 파라미터 조회74다.

기존 이미지에는 Berlin stack 지도 폴더가 없었다. 호스트 `/home/user/forza_controller_project/stack_master/maps/berlin`에서 복원한 지도·yaml·waypoint·속도파일 4개의 SHA256은 A의 기존 `step5-prep-20261201/evidence.sha256`과 모두 일치했다. 원본 지도는 공개 저장소에 복제하지 않는다.

원본 perception_cpp/state_estimation은 `/evidence/environment/gt-original.tar.gz`로 백업 후 팀장 패치 적용, 최신 `noise_test_1203/gt/speed_estimator.py`를 사용했다. 재현 시 같은 고정 worktree의 GUIDE/install.sh를 따르며 기존 환경에 패치를 중복 적용하지 않는다. 설치 activation의 환경 파일 수정은 이 컨테이너 안에 한정한다.

## 도구

`noise_relay.py`: yaw rate 전용 주입. `record_signals.py`: 발행 없는 timestamp/graph/TF 기록기. `snapshot_parameters.py`: 작은 batch parameter 조회. `run_trial.py`/`run_in_env.sh`: 팀장 run.sh 호출·별도 기록·시험 프로세스 정리. `run_matrix.py`: 통과 gate와 고정 manifest 확인 후 직렬 실행. `analyze.py`: 양쪽 GT bracket 50ms 이내의 header 시각 보간 및 모든 시도 보존. `plot_smoke.py`: 로컬 원본으로 진단 그림 생성. `summarize_matrix.py`: 미실행·준비 실패를 구분하고 동일 seed의 A 대비 차이를 집계한다. 완주 랩 수는 충돌 이전에 완료된 랩 수이며 진행 중 부분 랩은 제외한다.

```bash
# 기존 전용 컨테이너 내부
cd /tools
python3 -m unittest -v test_noise_relay test_analyze test_summarize_matrix
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=73 ROS_LOCALHOST_ONLY=1 python3 test_relay_ros.py
python3 validate_relay_parameters.py
# 원본 재분석
python3 analyze.py /evidence/smoke-base /evidence/smoke-base-r1 --out /evidence/smoke-summary.json
# 현재는 gate 실패로 의도적으로 실행을 거부한다.
python3 run_matrix.py --evidence-root /evidence/matrix
```

외부 환경과 기준 smoke가 해결된 뒤에만 새 결과 ID로 baseline을 검증하고 gate 증거를 갱신한다. 단순히 gate Boolean만 true로 바꾸지 않는다. 도구·요약의 공개 범위는 개발용 seed와 팀 저장소 공개 자료에 한정한다.

[기준 주행 실패 심층 분석](BASELINE_FAILURE_ANALYSIS.md): A/B/PF 비교, 사건 순서, 설치본 대조 및 자료 요청. `baseline_diagnose.py`는 보존 원시 기록만 읽으며 시뮬레이션을 실행하지 않는다.
