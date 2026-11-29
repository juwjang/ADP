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

## 목적과 역할 (쉽게)

우리 시스템은 플래너와 제어기가 모두 `mppi_racer` 노드 하나에 있다(원래 스택의 spline planner, 상태 기계, controller manager를 대신해 `/drive`를 직접 낸다). 이 노드는 1초에 40번(25 ms마다) "앞으로 1.5초 동안 어떻게 달릴까?"를 1,024가지 상상해 보고 점수가 가장 좋은 쪽으로 운전한다. **담당 A는 이 "상상하고 채점하는 엔진"**을 C++로 옮긴다. 권장 작업 순서는 `track` → `model` → `costs` → `command` → `mppi`다(아래 것이 위 것을 쓴다).

| 파일 | 하는 일 | 핵심 함수 | 이식 주의 |
|---|---|---|---|
| `track.py` (107줄) | 기준선을 0.1 m 간격 점으로 만들고 차 위치를 (s, d)로 바꾼다. s는 기준선을 따라간 거리, d는 옆으로 벗어난 거리 | `__init__`, `locate`, `project`, `s_diff` | 랩 경계에서 s가 0과 48.78을 넘나든다. 벡터에 없어 따로 시험 |
| `model.py` (189줄) | 핸들과 가속에 따른 차 움직임을 앞으로 30칸(1.5초) 굴려 본다 | `rollout_st`, `rollout_st_fast`(numba 버전) | numba 부분은 C++에서 그냥 루프. 속도 0.5 근처 전환과 서브스텝이 경계 |
| `costs.py` (158줄) | 상상 주행의 채점 규칙(기준선 이탈, 장애물, 벽, 충돌 시간) | `tracking_cost`, `obstacle_cost`, `bounds_cost`, `time_to_collision`, `ttc_cost`, `shield_*` | 짧은 함수들이라 `boundaries.json`과 비교하기 좋다 |
| `command.py` (55줄) | 계산값을 실제 `/drive` 명령으로 다듬는다 | `lowpass`, `predict_state`, `speed_command` | 가장 쉽다 |
| `mppi.py` (441줄) | **핵심.** 1,024가지를 만들고 굴리고 채점해 좋은 쪽으로 평균 | `_sample_noise`, `_rollout`, `_stage_costs`, `step`, `pp_steering_plan`, `speed_profile` | 난수가 어렵다. 파이썬과 같은 난수열은 못 만들어서 벡터는 잡음을 **고정 주입**해 비교한다. warm start, 이전 제어열, 그룹 기억을 콜백 사이에 보존 |

## 담당 B와 주고받는 것

1. **확정 장애물 목록** (B가 만들고 A가 받는다): 한 행은 `[s_start, s_end, d_lo, d_hi, vs, vd]`, +d는 진행 방향 왼쪽.
2. **그룹 계획 결과** (B의 `group_plan.plan`이 만들고 A의 `mppi.step` 안에서 부른다): 목표 d 매듭 `knots_s`(차 기준 상대 s), `knots_d`, 장애물별 좌우 선택 `sides`, `cost`, `n`.

호출 방향 때문에 A는 B의 `plan`이 필요하다. 처음에는 `plan`이 "결과 없음"을 돌려주는 **임시 구현으로 시작**하고, B가 완성하면 마지막에 연결한다. 첫 30분에 `Obstacle`, `GroupPlan`, `Track` 구조체 헤더를 B와 같이 정한다. 구조체 제안은 [INTERFACE](../docs/handover/phase2/INTERFACE.md). 최종 통합(`step`과 B의 `node` 연결)은 둘이 같이 한다.

## 왜 이렇게 나눴나

A는 상태가 거의 없는 순수 수치 계산(어려움: 숫자 일치와 25 ms 속도), B는 상태 기억과 ROS 입출력(어려움: 기억/잠금 로직과 `rclcpp`)이라 어려움의 종류가 다르다. 접점이 위 두 가지뿐이라 서로 기다릴 일이 적고, 벡터도 각자 따로 검증된다(A: `clear`, `obstacle`, `boundaries`). 줄 수는 약 950 대 940이고, 가장 어려운 `mppi.py`는 A, `group_plan.py`는 B로 나눠 한쪽에 몰리지 않게 했다. 2단계는 `margin_squeeze`(비용·MPPI 안)가 A, `grp_merge`와 `grp_ramp_k`(군집 계획 안)가 B다.
