# 공개 반영 검증 — 2026-12-07

- 완료 summary 30개를 원시 run.json 및 존재하는 race_result JSON의 결과·랩 수·랩타임·충돌과 대조했다. 완주7, 충돌22, 준비실패1이다. 조건이 다른 진단을 합산한 성공 확률이 아니다.
- 순서23~26은 MPPI seed1/1/2/3, 각3랩·충돌0이다. 새 컨테이너 no-relay 성공28번은 별도다. zero relay는27번 실패·29번 성공이다. PF seed는 미기록이다.
- manifest의 원시 증거 및 외부 입력 SHA256을 재계산해 일치 확인했다. 로컬 원본 보고서 SHA256도 보존됐다.
- 공개 JSON 전체 파싱, Python 구문검사, bash -n reproduce.sh 및 실제 로컬 입력을 사용한 --check-only를 통과했다.
- 네트워크가 없는 일회용 컨테이너에서 PF apply 후 YAML의1000/rm/angle_step9를 확인하고 restore 후 source/install YAML 모두 원본 SHA256으로 복원되는 것을 확인했다. ROS 주행은 실행하지 않았다.
- 원본 snapshot과 성공 컨테이너의 base/EKF launch 및 overlay 설정 유틸리티6개 지문이 일치했다. 원본/성공 설정·구현 비교는 environment_manifest.json에 있다.
- 기존 보고서는 원문 바이트를 보존하고 후속 링크만 추가했다. gate.json은 기존 HEAD와 바이트 단위로 동일하며 baseline_smoke_passed=false, duplicate_matrix_authorized=false다.
- 공개 파일은 문서·집계 JSON·재현 보조 스크립트만 포함한다. PF 원본 코드, 전체 race_stack, 비공개 패치, 원시 bag/CSV, 영상, 인증 정보, 빌드 산출물을 포함하지 않는다.
- git diff --check를 통과했다. 운영 코드 변경은 없다. staging 범위는 이 폴더와 상위 보고서2개로 제한한다.

이번에는 대규모 주행을 반복하지 않았다. 공개 wrapper의 전체 주행은 새로 검증하지 않았으며 완주 증거는 기존 로컬 실행 기록이다. 외부 입력과 이미지의 허가된 사본 없이는 공개 자료만으로 실행할 수 없다. 단일 근본 원인·공식 PF 설정 채택·장애물/노이즈 안정성은 검증 범위에 포함되지 않는다.
