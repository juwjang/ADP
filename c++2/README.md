# 담당 B: 계획과 ROS

목표는 그룹 계획, 장애물 확정, 정지 해소, 조건 감속과 ROS 노드 및 벤치마크를 C++로 이식하는 것이다. 읽는 순서는 [인수 개요](../docs/handover/README.md), [알고리즘](../docs/handover/ALGORITHM.md), [파라미터](../docs/handover/PARAMS.md), [벡터](../docs/handover/TEST_VECTORS.md), [체크리스트](CHECKLIST.md), [2단계](../docs/handover/phase2/PHASE2.md)다. 담당 A와 상태·자료형 접점은 [INTERFACE](../docs/handover/phase2/INTERFACE.md)로 맞춘다.

`python_reference/mppi_racer/`는 1단계 기준 파이썬 패키지 **전체(12개 파일)**다. 담당 파일은 group_plan.py, raw_confirm.py, stuck_release.py, cond_decel.py, node.py(와 benchmark.py)이고, 나머지(track, model, costs, mppi, command)는 `node.py`가 불러 쓰기 때문에 실행과 검증용으로 함께 둔다. 새 `forza_full` 컨테이너에서 이 폴더만으로 `cd python_reference && PYTHONPATH=. python3 -B -m pytest -q test`(ROS source 필요)를 돌리면 119개 통과, 1개 건너뜀이다. 1단계와 `../docs/handover/vectors/` 비교를 마친 후 [2단계 전체 소스와 테스트](../mppi/phase2/README.md)를 적용한다. 기준 테스트는 `python_reference/test/`에 있고 모듈 간 통합 시험을 위해 전체를 포함한다.

| 모듈 | 직접 시험 및 관련 시험 |
|---|---|
| group_plan | test_group_plan, test_merge; 2단계: test_group_pair, test_group_merge |
| raw_confirm | test_raw_confirm; 2단계: test_combo |
| stuck_release | test_stuck_release, boundaries 벡터 |
| cond_decel | test_cond_decel |
| node | test_node_publish, test_profiling |
| benchmark | test_profiling, 실행 측정 |

2단계 전용 시험의 실제 목록은 `mppi/phase2/test/`를 확인한다. 완료 기준은 체크리스트의 벡터·경계·연속 상태 비교와 최초 불일치 기록, 2단계 OFF/ON 별도 검증이다. ROS 입출력, 콜백, 지연과 주행도 별도 검증한다. 다른 모듈과 연동하는 테스트는 전체 소스 트리가 필요할 수 있다.

질문 창구: 
