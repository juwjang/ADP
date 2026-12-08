# 최종 검증 및 노이즈 재개 판단 — 2026-12-08

## 범위

초기 원인 분리 4판, 최종 검증 최대 6판으로 제한했다. 노이즈 본시험은 0회이며 A의 25판을 B 결과에 합산하지 않는다. 기존 gate의 `baseline_smoke_passed=false`, `zero_relay_smoke_passed=false`, `duplicate_matrix_authorized=false`는 변경하지 않는다. 개발용 3 seed 기준과 공식 gate/팀장 승인은 별개다.

시간 문제는 [TIME_SYNC_DIAGNOSIS.md](TIME_SYNC_DIAGNOSIS.md), PF 원인 분리는 [PF_INITIAL_ACCELERATION.md](PF_INITIAL_ACCELERATION.md)에 정리했다. 과거 실패와 이번 실패를 모두 보존하며 성공할 때까지 재시도하지 않는다.

최종 manifest는 중지 상태로 사전 작성됐지만, 비주행 preflight 도중 장시간 정지로 취소됐다. 서비스 원복 후 주행 0회 상태에서 [원본 manifest](validation_manifest_original.json)를 보존하고 [실행 manifest](validation_manifest.json)에 active 조건 변경을 기록했다. ID의 `timefix` 문자열은 기존 식별자일 뿐 영구 시간 해결 또는 NTP 중지 시험을 뜻하지 않는다. 최초 4판과 최종 검증 사이 외부 부팅 환경 변화가 있으므로 개선을 한 요인에 귀속하지 않는다.

## A-05 계약 확인

A 최신 `f62726c8ad748f14db365e64611ca3733ccd165e`, 팀장 최신 `d979724653a70860153cce14a55d5db45429a4e2`, B 기준 `64ae6e3a3e9bc640ce60362e11653db524f97ed8` 및 공식 node/control_core를 읽었다. 마지막 fetch에서 팀장 브랜치에 st16/phase2 통합 및 st34/st46 코드 변경이 추가됐으나 문서·gate·A-05 공동 승인 변경은 없었다. 이 새 운영 코드로 시험 조건을 바꾸지 않았다. 다른 브랜치를 수정하거나 merge하지 않았다.

| 항목 | 현재 확인 상태 |
|---|---|
| B ROS producer/writer, A 분석기/internal Profile | 기존 제안 방향은 일치하나 최종 공동 승인 확인 안 됨 |
| received/accepted/consumed, 5개 입력 sequence | received 계측과 제안 존재; accepted/consumed 최종 계약 미합의 |
| reset epoch/generation | 통합 계약 미확정 |
| publish 예외/종료 metadata | 통합 계약 미확정 |
| OFF/timing-only/full Profile | 제안 상태, 공동 확정 근거 없음 |
| 작업·리뷰 범위/최종 통합 담당 | 최종 공동 승인 확인 필요 |

[A05_B_RESPONSE](../../b-followup-20261202/A05_B_RESPONSE.md) 및 기존 인수인계 제안을 재작성하지 않았다. 계약 확정 전 운영 계측 구현을 시작하지 않았다. 공식 B core의 odom-stale/pose-stale 경로와 시험 kit의 pose-stale 경로를 구분해야 한다. 이번 결과는 고정 kit `251497251b65fee4d574e0648843b61eba2877a6` 기준이다.

## 재현·인수 조건

원시 자료는 `/home/user/adp-final-followup-20261208/`, 이전 자료는 `/home/user/adp-local-baseline-repair/`, `/home/user/adp-zero-relay-20261207/`에 보존한다. 이미지 `sha256:fcb5c931246928a30ef3a70a2a6f5dbaa53acd6ec8d199513033320b2b2ca96d`와 비공개 runtime 묶음이 있어야 재현 가능하다. 공개 저장소만으로 실행 가능한 배포본으로 표현하지 않는다.

```bash
# 기존 원시 증거 집계: 주행 추가 없음
cd /home/user/projects/ADP
python3 b-noise-followup-20261203/final-followup-20261208/collect_final.py
# 시간 서비스 상태: 읽기 전용
systemctl show systemd-timesyncd -p ActiveState -p UnitFileState
```

추가 주행은 이 작업 예산을 모두 확인한 뒤 새 manifest·고유 ID·목적을 정해야 한다. `run_one.py`는 기존 결과를 덮어쓰지 않고 컨테이너 소유 label, 이미지, mount, 서비스 상태를 검사한다. 각 판 전체 컨테이너 재시작, 원본 runtime 복원, PF1000/rm 적용, 계측 AST/지문 검사 후 시작한다. 소유 컨테이너 외 공식 개발 환경에는 적용하지 않는다.

PF 담당자에게는 최초 yaw/위치 오차 전 실제 motion action/scan·EKF 소비 순서 분리를, 호스트 담당자에게는 시간 공급자 근본 원인과 suspend 시 복구 방식을, 팀장/A/B에게는 중복 노이즈 시험 승인 및 A-05 계약 확정을 인수한다. 현재 추가로 사용자가 실행해야 하는 호스트 설정 명령은 없다.

## 최종 실행 결과 — 2026-12-09 집계 확정

최초 4판과 최종 6판을 합쳐 **10판 출발, 7판 완주, 벽 충돌 3판, 준비 실패 0판**이다. 별도의 중단된 비주행 preflight 1건은 주행 수에 포함하지 않는다. 최종 6판은 direct 2/3, zero 3/3 완주했다. 모든 판의 최초 유효 drive 기록과 설정·지문·graph 검증을 통과했다. `validated=true`는 이 증거 검증이며 시간 환경이 정상이라는 뜻이 아니다.

| MPPI seed | 경로 | 결과 | 초기 PF 위치 RMSE m | 초기 yaw RMSE rad | stop 표본 | 분석 구간 clock step |
|---:|---|---|---:|---:|---:|---|
| 1 | direct | 3랩 / 무충돌 | 0.1387 | 0.0210 | 0 | 없음 |
| 1 | zero | 3랩 / 무충돌 | 0.1572 | 0.0222 | 0 | -418.5ms |
| 2 | direct | 1랩 / 벽 충돌 | 0.2305 | 0.0324 | 0 | +216416.4ms |
| 2 | zero | 3랩 / 무충돌 | 0.1635 | 0.0251 | 3 | -538.3ms |
| 3 | direct | 3랩 / 무충돌 | 0.1368 | 0.0207 | 3 | -553.3ms |
| 3 | zero | 3랩 / 무충돌 | 0.1438 | 0.0194 | 2 | -545.5ms |

분석 구간은 첫 유효 drive부터 충돌 또는 마지막 기록 drive까지다. 완주 후 종료 준비 구간이 포함될 수 있으므로 후반부 오차를 모두 랩 주행 중 오차로 단정하지 않는다. stop은 에피소드 수가 아닌 명령 표본 수다.

**zero 3개 seed 완주 조건만 충족했고 시간 안정성·재개 조건은 미충족이다.** zero seed1/2/3에서 각각 약 -418/-538/-546ms 역행이 관측됐고 control pose 수신 공백은 약 439/601/585ms였다. seed2/3에는 stop 3/2표본이 남았다. seed3 zero에는 별도 drive 수신 공백 362ms도 있었다. zero의 고유 timestamp 짝 4864/5185/5769개에서 yaw rate 최대 차이는 모두 0이며 EKF의 relay 구독 및 실제 imu0 설정도 확인했다. 중복 timestamp는 짝 비교에서 제외했으므로 모든 IMU 메시지의 EKF 소비를 보증하지 않는다.

seed2 direct는 약 21.542초에 realtime-minus-monotonic이 **+216.416초** 점프하고 22.113초에 충돌했다. 전체 구간 PF 위치 RMSE 39.58m/최대 261.73m는 이 환경 이상을 포함한 원시 계산값으로, 일반 PF 성능 비교에 사용하지 않는다. 첫 위치 >.5m는 1.237초에 이미 있었고 PF 공백 365ms도 동반됐다. 큰 전진 step의 공급자와 절전 여부는 확정하지 않았다. 이 판의 충돌은 보존하되 PF 단독 원인 시험으로 인정하지 않는다. 환경 이상은 사후 계측 분석에서 발견됐으며 배치 중 reason은 collision이어서 다음 사전 계획 판이 실행됐다. 추가 재시도는 하지 않았다.

최종 timer 사전 검사가 정상이었어도 실제 6판에서는 시간 문제가 재발했다. 따라서 `zero_three_seed_passed=true`, `zero_time_clean=false`, `development_resume_ready=false`로 분리한다. 노이즈 본시험은 **0회**, 공식 gate는 원본과 바이트 일치하며 팀장 중복 시험 승인은 확인되지 않았다. 12월 8일 목표까지 영구 시간 해결·PF 단일 원인 규명·노이즈 본시험은 완료하지 못했고, 최종 증거 정리는 12월 9일에 마쳤다.

## 종료 검증

계측 중립성 시험 1개 통과, Python 문법·JSON·문서 링크 및 diff 검사를 통과했다. 소유 컨테이너의 원본 runtime을 복구한 뒤 35개 파일 지문을 확인했다. 이전 성공 묶음 12개, 기존 증거 90개, 이전 zero 원시 증거 30개도 기존 SHA256과 일치한다([preservation.json](preservation.json)). 시간 서비스는 active/enabled로 유지했다.

전체 오프라인 재집계는 소유 컨테이너와 로컬 원시 묶음이 준비된 상태에서 다음 명령으로 수행한다(추가 주행 없음).

```bash
python3 b-noise-followup-20261203/final-followup-20261208/finalize_analysis.py
```
