# B — seed 2029 정지 원인 분석

2026-12-03 · 2차 추가 작업 · **원인 확정 및 현재 B replay 차단: 해당 실행의 원본 입력 부족**

## 확인한 실행과 구분

분석 시작 B는 `0e3892a10a270a4c28bdba6fc991c839ef6e300b`, 고정 A는 `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`다. 현재 B의 운영 구현을 과거 팀장 사본과 동일하다고 취급하지 않았다.

| 자료 | 실제 확인 내용 | 해석 한계 |
|---|---|---|
| 팀장 `8039ac7`의 `c++1/leader_request_20261201/REQUEST_A.md` | C++ 10랩 16판 중 9판 완주, 벽 충돌 6건·정지 1건. A `80ad37c`, B는 팀장 별도 사본. 설정 C, 배율 0.7, 요청 장애물 3개, PF, K1024 | 정지 1건의 run ID·seed·lap·시각·실제 B SHA 및 trace가 없음. 이 요약만으로 seed 2029 정지라고 확정 불가 |
| 같은 브랜치 `jang_work_20261201/README.md` | 공개 사본은 A `d032f76`, B `3325577` 위 진단·옵션 추가라고 설명 | 과거 16판 실행 바이너리의 지문이나 정확한 소스 snapshot을 대체하지 못함 |
| `LEDGER_scenes.md` TEN3의 G2029_1 | 설정 C 9번째 랩 벽 충돌, s≈48.4, d≈+0.68; scorer lap 8은 9번째 랩 | 정지 사례가 아닌 벽 충돌. 최신 B의 결함 증거로 사용하지 않음 |
| 기존 `docs/2026-11-25-stall-types-analysis.md` | 과거 Python S07_2029_o1_B: 진입 71.005초, 지속 27.027초, s21.457/d−0.085. PC1_2029_o1_B: 진입 65.050초, 지속 12.276초 | 원본 trace 재분석 결과가 아니라 보존된 과거 분석 문서의 수치 |
| 기존 `docs/2026-11-24-scale07-36.md` | S07_2029_o1_B는 10랩 완주했으며 6번째 랩에 약26.9초 정지. 대표 표본 shield=1, TTC .39, speed_cmd .0153, accel 7.9968 | 문서 간 시간·지속 차이는 검출/표본 기준 차이일 수 있으나 원본 없이 정렬 불가. 최근 C++ 정지와 별개 |

설정 C 문서값: `grp_merge=1, margin_squeeze=1, grp_ramp_k=1, grp_c_min=.05, squeeze_floor_d=.05, bounds_margin=.08, grp_cl_w=300, grp_cl_thr=.20`. Y와 혼동하지 않는다. 실제 장애물 수·배치, 초기 pose, 정지 시각/lap, 모든 적용 파라미터 및 B 바이너리 지문은 해당 C++ 정지 실행에서 **미확보**다.

## 조사 범위와 원본 자료

- `git fetch origin` 수행. B 원격은 시작 HEAD와 동일. A `2f56002`, 팀장 `8039ac7` 자료를 읽기 전용으로 확인했다.
- 12/3 새 `origin/noise-test-1203` (`3ab9607`)는 `noise_test_1203/`에 소스 사본·설정·하니스를 추가했다. B 현재 경로의 직접 변경은 없고 병합하지 않았다. README에는 seed 2030 무장애물 결과와 MPPI seed별 편차가 있으나 대상 seed 2029 정지 로그는 없다. 이 새 사본도 과거 실행의 증거로 소급하지 않는다.
- 저장소/팀장 Git 파일 목록, WSL `/home/user/projects`, `/tmp`의 제한 깊이 파일 검색, `/home/user` 관련 디렉터리, `adp-cpp2-dev`의 `/tmp`, `/work`, `/home/misys`에서 관련 원본을 조사했다. 일부 시스템 `/tmp` 디렉터리는 접근 불가였다.
- 보존된 B 컨테이너 로그는 합성 부하·노드 인수 시험이며 대상 Berlin 정지 실행이 아니다. 호스트의 `tln_training` seed2029 bag은 다른 학습 자료라 대상 실행 입력으로 사용하지 않았다.
- 팀장 문서가 가리키는 `work/diag3/data`, `trace.csv`, `race_result`, S07/PC1 원본 archive는 이 조사 범위에서 확보하지 못했다. 다른 호스트·외부 컨테이너 전체에 파일이 없다는 주장은 아니다.
- 지정된 A 2차 계획서 파일명은 현재 저장소/관련 검색과 Windows Downloads에서 발견하지 못했다. 원격 A의 HANDOFF/TIMING_DESIGN/VALIDATION 및 B 필수 인수 자료를 기준으로 진행했다.

## 단계별 원인 판정

| 후보 | 현재 판정 |
|---|---|
| MPPI 자체 정지 / shield / shield_stop_dist | 최근 C++ 대상 실행에서는 미확인. 과거 Python 표본은 shield=1·양의 가속이지만 전체 단계 원인을 확정하지 못함 |
| release hold·진입 조건 / escape 기하 실패 | 연속 내부 상태·후보 사유 없음. 판정 불가 |
| cond_decel·visibility·unstick·start cap | 단계별 전후 명령 없음. 최초 제한 지점 판정 불가 |
| pose/odom stale / fault latch | 수신 시각과 freshness, 상태 사유 로그 없음. 판정 불가 |
| raw/tracked·그룹 기억·sides/knots | 실제 관측 상자와 계획 이력 없음. 명목 장애물 배치를 실제 인식으로 대체하지 않음 |
| 외부 충돌·시뮬 정지 | G2029_1은 벽 충돌로 기록됨. 대상 정지 실행과 연결할 run ID 필요 |

**정지 전후 callback과 최초 속도 제한 시점은 추출하지 못했다.** 같은 state/MPPIResult/관측 이력이 없어 현재 ControlCore offline replay는 미실행이다. 신규 합성 안전성 결함은 발견·수정했지만 seed 2029의 원인으로 연결할 증거는 없다.

TTC·안전 마진·강제정지·escape 조건을 완화하지 않았고 자동 재출발 및 seed/위치 예외도 추가하지 않았다. Berlin 폐루프는 0회다.

## 팀장에게 전달할 요청문

> 최근 C++ 16판 중 정지 1건이 seed 2029인 실행의 run ID와 원본 폴더를 부탁드립니다. A/B 전체 SHA 또는 실제 소스 snapshot·바이너리 SHA256, launch/YAML과 override/MPPI seed, 요청·실제 장애물 수와 랩별 배치, 초기 pose/PF 상태, race_result 및 collision/race 로그, 정지 전후 연속 trace/profile/ROS bag이 필요합니다. 특히 pose/odom 수신·stamp, raw/tracked 원본 상자와 vs/vd, 그룹 sides/knots·기억, MPPI steer/accel/speed/TTC/shield, shield_command/forced_stop, release hold·후보 거부 사유, 각 cap 전후와 최종 /drive가 있어야 최초 제한 단계를 구분할 수 있습니다. G2029_1 벽 충돌이나 과거 S07/PC1 Python 정지와 다른 실행인지 확인 부탁드립니다. 현재 B 인수 HEAD와 팀장 사본은 다르며, 자료 수령 뒤 동일 입력 offline replay부터 하겠습니다.

메시지는 전달용 초안이며 자동 발송하지 않았다. 자료 확보 후 callback 시간축을 연결하고 과거 사본→현재 B 순으로 재생한다. 이번 기능 검증은 Berlin 운영 승인이 아니다.
