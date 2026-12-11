# 컨테이너에 최종 적용된 GT 제거 파일 (2026-12-01)

`/home/misys/forza_ws/race_stack/` 기준 경로. 원본 백업은 컨테이너 `/tmp/gt_backup/orig.tar`(perception_cpp, state_estimation 전체).

적용 순서와 수정 내용:
1. Codex 패치 01 (detect: GT TF → PF TF, 오프셋 0.27, TF 없으면 스캔 폐기) — 줄바꿈이 CRLF인 원본에 맞춰 적용.
2. Codex 패치 02 (EKF 속도 입력을 `/drive` 명령 기반 모델로 교체, `ekf_gt_free.yaml`, `speed_estimator`).
   - **수정 1**: 패치가 켜 놓은 `ekf_launch.py`의 EKF `use_sim_time: True`를 원본대로 주석 처리(시뮬이 /clock을 내지 않아 EKF가 멈추고 PF 초기화 실패).
   - **수정 2**: `speed_estimator` 노드의 `use_sim_time`을 False로.
   - **수정 3**: 속도 모델 계수를 실제 데이터(`speedcmp.py` 기록, GT와 비교)에 맞춰 식별: 시정수 0.12 s, 가속 한계 8, 감속 한계 10, 이득 0.97, EKF 입력 분산 속도 0.01·횡 0.1. 속도 오차 RMS 0.38→0.064 m/s(6판 검증 0.067~0.074). `max_decel`, `speed_gain` 파라미터 추가.
3. 패치 03 (detect: PF TF 0.04 s 지연을 EKF 속도·각속도로 외삽 보정, `pf_lead_s`, `odom_topic`). PF 지연은 PF 위치를 GT에 시간 이동시켜 최적 이동 +0.04 s로 측정.

시험 도구(개발용, 제출물 아님): `speedcmp.py`(속도·자세 기록).
