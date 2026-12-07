# 2026-12-07 후속 시험 증거·검증

신규7회 시도(출발6): 완주5/충돌1/준비실패1. zero2/3 완주로3연속 기준 미통과. noise0회. 운영 설정/기존 gate 변경 없음.

- [판정·재개·공유 메시지](../ZERO_RELAY_VALIDATION.md)
- [시간 역행 분석](../TIME_RESET_ANALYSIS.md)
- [실제 전 시도](results.json), [검증 기록](verification.json)
- manifest.json은 실행 전 고정6판, amendment-1.json은 진단 후 준비실패1회 재시도 기록이다.
- prior_*는 기존 지정3판만 분석한 결과, new_*는 신규 출발6판의 결과다. 준비실패는 results.json에 있으며 주행 분석 파일에 가짜0행으로 넣지 않았다.
- 원시 증거 `/home/user/adp-zero-relay-20261207/experiments/`; 기존 원본 `/home/user/adp-local-baseline-repair/`의12개 입력 및90개 원시 결과 지문 일치를 재확인했다. bag/CSV는 공개하지 않았다.
- test_reproduce_failure.py: 누락 parameters.json이 setup_error를 가리지 않는 회귀시험1개 PASS. Python 구문/JSON 파싱/bash -n/git diff --check PASS. 실제 주행 설정/graph/scorer 대조는 collect_results.py로 검증했다.
- timer_probe.py는70초 별도 domain75 진단이며 주행/노이즈 시험 판수가 아니다. 실험 후 이번 전용 컨테이너만 정지했다.

## 분석 재실행

호스트의 audit_timing.py 및 collect_results.py는 Python 표준 라이브러리만 사용한다. audit_errors.py는 허가된 복구 묶음의 `/tools/analyze.py`와 numpy가 있는 ROS 컨테이너에서 실행한다. 온라인 노드/메시지를 바꾸지 않는다.

```bash
python3 audit_timing.py /home/user/adp-zero-relay-20261207/experiments /tmp/new-audit.json zr1207-s1-direct zr1207-s1-zero zr1207-s2-direct-r1 zr1207-s2-zero zr1207-s3-direct zr1207-s3-zero
python3 collect_results.py /home/user/adp-zero-relay-20261207/experiments /tmp/attempts.json
python3 test_reproduce_failure.py
# 컨테이너에서, /evidence와 /tools가 허가된 입력을 가리킬 때:
python3 /tmp/audit_errors.py /evidence /repair/reanalysis.json zr1207-s1-direct zr1207-s1-zero zr1207-s2-direct-r1 zr1207-s2-zero zr1207-s3-direct zr1207-s3-zero
```

주행 재개는 상위 검증 보고서의 새-ID 절차를 따른다. 재주행 없이 같은 JSON을 재계산하는 분석과 새로운 주행 증거를 구분한다.

## 전체 변경 파일

- `b-noise-followup-20261203/ZERO_RELAY_VALIDATION.md`
- `b-noise-followup-20261203/TIME_RESET_ANALYSIS.md`
- `b-noise-followup-20261203/NOISE_TEST_REPORT.md`
- `b-noise-followup-20261203/baseline-repair/README.md`
- `b-noise-followup-20261203/baseline-repair/reproduce.py`
- `b-noise-followup-20261203/zero-relay-20261207/amendment-1.json`
- `b-noise-followup-20261203/zero-relay-20261207/audit_errors.py`
- `b-noise-followup-20261203/zero-relay-20261207/audit_timing.py`
- `b-noise-followup-20261203/zero-relay-20261207/collect_results.py`
- `b-noise-followup-20261203/zero-relay-20261207/manifest.json`
- `b-noise-followup-20261203/zero-relay-20261207/new_audit.json`
- `b-noise-followup-20261203/zero-relay-20261207/new_errors.json`
- `b-noise-followup-20261203/zero-relay-20261207/prior_audit.json`
- `b-noise-followup-20261203/zero-relay-20261207/prior_errors.json`
- `b-noise-followup-20261203/zero-relay-20261207/results.json`
- `b-noise-followup-20261203/zero-relay-20261207/test_reproduce_failure.py`
- `b-noise-followup-20261203/zero-relay-20261207/timer_probe.json`
- `b-noise-followup-20261203/zero-relay-20261207/timer_probe.py`
- `b-noise-followup-20261203/zero-relay-20261207/verification.json`
- `b-noise-followup-20261203/zero-relay-20261207/README.md`
