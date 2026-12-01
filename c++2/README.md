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

## 목적과 역할 (쉽게)

우리 시스템은 플래너와 제어기가 모두 `mppi_racer` 노드 하나에 있다(원래 스택의 spline planner, 상태 기계, controller manager를 대신해 `/drive`를 직접 낸다). **담당 B는 이 노드의 "눈, 작전, 비상장치, 반장"**, 즉 장애물을 확정하고, 어느 쪽으로 피할지 정하고, ROS로 입출력하는 부분을 C++로 옮긴다. 권장 작업 순서는 `raw_confirm` → `cond_decel` → `stuck_release` → `group_plan` → `node`다.

| 파일 | 하는 일 | 핵심 함수 | 이식 주의 |
|---|---|---|---|
| `raw_confirm.py` (95줄) | 인식 후보를 몇 프레임 연속 확인해 "확정 장애물"로 만들고 가까운 것은 병합 | `update`, `confirmed`, `merge_obstacles` | 연결 규칙, 확정 횟수, 사라지는 시간(TTL) 경계 |
| `cond_decel.py` (21줄) | 장애물이 앞에 있을 때만 속도 상한을 계산(기본 꺼짐) | `cond_decel_cap` | 한 함수라 연습용 |
| `stuck_release.py` (183줄) | 비상 브레이크로 멈춘 차를 일정 조건에서만 아주 천천히 풀어 줌(기본 꺼짐) | `consider`, `_safe`, `reset` | 시간 경계와 활성 전환. `boundaries.json`, `test_stuck_release` |
| `group_plan.py` (266줄) | 장애물이 모여 있으면 좌/우 조합을 모두 시험해 가장 싼 조합과 목표 d 경로를 만든다 | `plan`, `_evaluate`, `_side_target`, `dref_profile` | 조합 수가 2^n. "기억된 쪽"과 "잠금" 상태가 콜백 사이에 남는다(`continuous.json`) |
| `node.py` (376줄) | ROS 노드: 센서와 경로를 받고 40 Hz로 `step`을 부르고 `/drive`를 낸다 | `waypoints_cb`, `pose_cb`, `odom_cb`, `obstacles_cb`, `raw_cb`, `control_cb`, `publish`, `_refresh_obstacles` | 계산은 없고 연결만이지만 `rclcpp`로 다시 써야 한다. 오래된 pose 처리와 토픽 이름 주의 |

## 담당 A와 주고받는 것

1. **확정 장애물 목록** (B가 만들고 A가 받는다): 한 행은 `[s_start, s_end, d_lo, d_hi, vs, vd]`, +d는 진행 방향 왼쪽.
2. **그룹 계획 결과** (B의 `group_plan.plan`이 만들고 A의 `mppi.step` 안에서 부른다): 목표 d 매듭 `knots_s`(차 기준 상대 s), `knots_d`, 장애물별 좌우 선택 `sides`, `cost`, `n`. 실패하면 "결과 없음".

A가 `plan`을 필요로 하므로, A는 처음에 `plan`이 "결과 없음"을 돌려주는 임시 구현으로 시작한다. B는 `plan`을 먼저 완성해 A에게 알리면 좋다. 첫 30분에 `Obstacle`, `GroupPlan`, `Track` 구조체 헤더를 A와 같이 정한다(제안은 [INTERFACE](../docs/handover/phase2/INTERFACE.md)). 최종 통합(A의 `step`과 B의 `node` 연결)은 둘이 같이 한다.

## 왜 이렇게 나눴나

A는 상태가 거의 없는 순수 수치 계산, B는 상태 기억과 ROS 입출력이라 어려움의 종류가 다르고, 접점이 위 두 가지뿐이라 서로 기다릴 일이 적다. 벡터도 B는 `continuous`(그룹과 인식의 여러 스텝 상태), `boundaries`(정지 해소), `obstacle`로 따로 검증한다. 줄 수는 약 950 대 940이고 가장 어려운 두 파일(`mppi.py`는 A, `group_plan.py`는 B)이 한쪽에 몰리지 않는다.
