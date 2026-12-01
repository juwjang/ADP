# 성호님께 — Phase 2 Step 4 공동 검증 결과

성호님, A 환경의 독립 결선 검증은 **PASS**입니다. Phase 2 A `80ad37c9aa0b9e618c76e59eeefcb6db3750082c`와 B `3325577bc20257c2d57f977ed04bb8ed22474734`를 사용했습니다. OFF 기준은 Phase 1 A `f4b4e45fa6e8dec802b5502f3ffcebc5f9e79029`와 B `1648c8bef7032cfe56c3152f4c86f2842333637b`입니다.

- Fresh Release는 183/183과 188/188, 최신 B 단독은 10/10이었습니다. H3 정지 래치 15개 주입 조합을 모두 확인했습니다.
- A 공식 OFF는 64프레임·242,016,284바이트 동일, B OFF는 39콜백·3,827,282개 필드 요소와 시나리오별 전체 SHA 동일입니다. 실제 GroupPlanner Y/Y+clip은 각 39콜백 통과, 최대오차는 둘 다 9.095e-13입니다. 최종 [1,T] TTC와 별도 측면 기억 만료 시험도 일치했습니다. [교차 비교](summary/cross.json) · [추가 필드 결과](summary/extra-strict.json)
- **B의 `phase2_joint.py::compare`도 수정이 필요합니다.** 현재 식은 기준이 +∞이면 실제 7 또는 −∞도 통과시킵니다. 유한 쌍에만 기존 허용식을 쓰고, 무한대는 부호까지 일치시켜 주세요. 이번 필드에는 NaN 허용 항목이 없습니다. A의 `matches`·`equal`과 `selftest`를 함께 전달드립니다. NumPy 환경에서 이 디렉터리로 이동해 `python3 -B -c 'from strict import selftest; selftest()'`로 경계 시험만 실행할 수 있습니다. 기존 B trace가 있으면 `python3 -B strict.py <trace_디렉터리> <새_결과.json>`으로 다시 검사할 수 있습니다. [비교기와 경계 시험](strict.py) · [강화 비교 결과](summary/strict.json)
- ROS OFF/Y smoke는 정상 발행·raw 구독·동일 형상 속도 갱신 후 발행 지속·stale 정지를 통과했습니다. Berlin 공동 평가는 전체 Python/C++ 노드의 시간·후처리·최종 /drive 차등, 실제 ROS H3 정지 발행, reset·escape 경계, 장시간 센서 부하에서의 25 ms 초과와 정지·복구 동작을 확인하고 팀에서 평가 조건을 합의한 뒤 착수하면 됩니다. [검증 보고서 및 재현 명령](REPORT.md)

이주환 드림
