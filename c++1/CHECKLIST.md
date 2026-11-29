# 담당 A 이식 체크리스트

순서: 1단계 기본 이식과 아래 벡터 검증을 모두 마친 뒤 2단계를 진행한다. 벡터는 저장소의 `docs/handover/vectors/`에 한 벌만 둔다(이 폴더에서는 `../docs/handover/vectors/`). 형상, 순서, 분기, 비유한값 종류는 정확히 일치하고 수치는 `abs(a-b) <= 1e-12 + 1e-9*abs(reference)`를 적용한다. 비트 동일은 같은 환경에서 진단한다. 벡터가 다루지 않는 기능은 별도 테스트를 만들어야 한다. ROS 자체를 이 벡터가 실행하지 않는다.

## 1단계

- [ ] `track.py` (107줄), 함수: __init__:9, interp:20, locate:41, project:45, s_diff:63, _segments_cross:69, cross:71, sight_distance:83. 벡터: clear.json, obstacle.json, continuous.json. 검증: 투영 인덱스와 경계, 랩 경계 및 동점 별도 시험. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `model.py` (189줄), 함수: rollout_with_steering_lag:5, rollout:43, rollout_st:54, _st_kernel:110, rollout_st_fast:173. 벡터: clear.json, obstacle.json, continuous.json. 검증: 궤적과 조향 배열, 속도 0.5 전환 및 서브스텝 별도 시험. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `costs.py` (158줄), 함수: tracking_cost:8, speed_cost:13, bounds_cost:28, wall_hit_cost:35, obstacle_gaps:43, obstacle_cost:63, time_to_collision:72, ttc_cost:85, smoothness_cost:90, shield_speed:97, shield_command:104, lateral_accel_cost:112, side_targets:118, side_pref_cost:138, side_room:154. 벡터: clear.json, obstacle.json, boundaries.json. 검증: 단계 비용, TTC와 shield 경계 비교. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `mppi.py` (441줄), 함수: _wrap_angle:118, __init__:123, _sample_noise:141, pp_steering_plan:158, speed_profile:196, _frenet:207, _rollout:219, _update_side_memory:235, _stage_costs:273, step:329, mark:340. 벡터: clear.json, obstacle.json, continuous.json. 검증: 고정 noise 주입 후 후보부터 비용, 가중치, 제어열, 궤적, 명령까지 비교. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `command.py` (55줄), 함수: __init__:7, estimate:13, command:20, speed_command:25, lowpass:35, predict_state:40. 벡터: clear.json, obstacle.json. 검증: 최종 명령의 조향 필터와 속도 계산 비교. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.

## 2단계: 1단계 통과 후

- [ ] `mppi.py`의 _obstacle_margins와 _stage_costs, `costs.py`의 side_room: margin_squeeze OFF에서 1단계 출력 바이트 동일. ON에서 좌우 통로·하한·slack·장애물 중심 경계 및 빈 입력을 시험하고 ../mppi/phase2/test/test_margin_squeeze.py와 ../mppi/phase2/test/test_combo.py를 참고한다. 기존 clear.json, obstacle.json은 OFF 기준만 제공한다. ON의 Python 기준 결과를 추가 생성해 비교한다. 완료: OFF와 ON 전체 비교 및 경계가 통과한다.

2단계의 OFF 바이트 비교 조건과 ON 한계는 [PHASE2.md](../docs/handover/phase2/PHASE2.md)를 따른다. 실제 C++ 빌드·ROS 통합·주행 및 지연은 이 체크리스트 작성으로 수행된 것이 아니다.
