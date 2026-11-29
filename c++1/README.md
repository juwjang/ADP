# 담당 A: 수치 핵심

목표는 CPU MPPI의 트랙, 차량 모델, 비용, 샘플링·최적화, 명령 처리를 C++로 이식하는 것이다. 읽는 순서는 [인수 개요](../docs/handover/README.md), [알고리즘](../docs/handover/ALGORITHM.md), [파라미터](../docs/handover/PARAMS.md), [벡터](../docs/handover/TEST_VECTORS.md), [체크리스트](CHECKLIST.md), [2단계](../docs/handover/phase2/PHASE2.md)다. 담당 B와 상태·자료형 접점은 [INTERFACE](../docs/handover/phase2/INTERFACE.md)로 맞춘다.

`python_reference/mppi_racer/`는 1단계 기준 파이썬 패키지 **전체(12개 파일)**다. 담당 파일은 track.py, model.py, costs.py, mppi.py, command.py이고, 나머지(group_plan, raw_confirm, stuck_release, cond_decel, node, benchmark)는 `mppi.step`이 그룹 계획을 부르는 등 서로 호출하기 때문에 실행과 검증용으로 함께 둔다. 새 `forza_full` 컨테이너에서 이 폴더만으로 `cd python_reference && PYTHONPATH=. python3 -B -m pytest -q test`(ROS source 필요)를 돌리면 119개 통과, 1개 건너뜀이다. 1단계 수치와 경계를 `../docs/handover/vectors/`로 비교하고 통과한 후 [2단계 전체 소스와 테스트](../mppi/phase2/README.md)를 이식한다. 기준 테스트는 `python_reference/test/`에 있고 모듈 간 통합 시험을 위해 전체를 포함한다.

| 모듈 | 직접 시험 및 관련 시험 |
|---|---|
| track | test_track, test_projection_equivalence |
| model | test_model, test_steering_observer |
| costs | test_costs, test_ttc_overlap, test_wall_hit, test_side_pref; 2단계: test_margin_squeeze |
| mppi | test_mppi, test_exploration, test_shield_fix, test_profiling; 2단계: test_combo |
| command | test_command, test_node_publish |

완료 기준은 체크리스트의 벡터·경계·연속 상태 비교와 최초 불일치 기록, 2단계 OFF/ON 별도 검증이다. C++ 빌드와 ROS 통합, 지연 및 주행 결과도 별도로 기록한다. 다른 모듈과 연동하는 테스트는 전체 소스 트리가 필요할 수 있다.

질문 창구: 
