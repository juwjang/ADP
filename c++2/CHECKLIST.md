# 담당 B 이식 체크리스트

순서: 1단계 기본 이식과 아래 벡터 검증을 모두 마친 뒤 2단계를 진행한다. 벡터는 저장소의 `docs/handover/vectors/`에 한 벌만 둔다(이 폴더에서는 `../docs/handover/vectors/`). 형상, 순서, 분기, 비유한값 종류는 정확히 일치하고 수치는 `abs(a-b) <= 1e-12 + 1e-9*abs(reference)`를 적용한다. 비트 동일은 같은 환경에서 진단한다. 벡터가 다루지 않는 기능은 별도 테스트를 만들어야 한다. ROS 자체를 이 벡터가 실행하지 않는다.

## 1단계

- [ ] `group_plan.py` (266줄), 함수: __init__:12, _walls:39, _side_target:45, _limits:61, _ramp_fits:67, _ramp_over:76, _kappa_eff:87, plan:96, search:133, _evaluate:175, dref_profile:259. 벡터: continuous.json. 검증: 연속 벡터의 그룹 결과와 기억 비교, 선택 및 잠금 경계 추가 시험. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `raw_confirm.py` (95줄), 함수: __init__:11, _valid:23, update:33, confirmed:77, merge_obstacles:82. 벡터: continuous.json. 검증: 연속 벡터의 raw 후보 비교, 연관·확정·TTL·병합 경계 추가 시험. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `stuck_release.py` (183줄), 함수: __init__:28, reset:49, observe:54, consider:57, _safe:103. 벡터: boundaries.json. 검증: 시간 경계, 활성 및 shield 해제 reset 비교. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `cond_decel.py` (21줄), 함수: cond_decel_cap:9. 벡터: clear.json, obstacle.json. 검증: 벡터에서 기본 OFF 경로만 비교하고 ON 경계는 별도 시험. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.
- [ ] `node.py` (376줄), 함수: __init__:25, waypoints_cb:139, pose_cb:162, odom_cb:168, obstacles_cb:171, raw_cb:178, _refresh_obstacles:189, publish:196, control_cb:206, report_cb:343, destroy_node:356, main:363. 벡터: clear.json, obstacle.json, continuous.json, boundaries.json. 검증: 벡터의 최종 명령과 대조, 콜백·오래된 pose·토픽은 별도 시험. 완료: 해당 기록과 별도 경계 시험이 일치하고 불일치 원인을 기록한다.

## 2단계: 1단계 통과 후

- [ ] `group_plan.py`의 plan, _evaluate와 `mppi.py`의 step: grp_merge, grp_ramp_k 및 grp_pair_w를 이식하고 grp_cl_w, grp_c_min과 기존 grp_clip 분기를 유지한다. continuous.json은 1단계 기준이며 ON 비교 벡터가 아니다. ../mppi/phase2/test/test_group_merge.py, ../mppi/phase2/test/test_group_pair.py, ../mppi/phase2/test/test_combo.py와 기존 그룹 테스트를 참고해 연속 같은 방향, 곡률, 쌍 가중치, clip 0/1/2, 기억과 여유 경계를 별도 시험한다. 완료: 새 플래그 OFF는 1단계와 바이트 동일, ON은 Python 기준과 비교 통과한다.

2단계의 OFF 바이트 비교 조건과 ON 한계는 [PHASE2.md](../docs/handover/phase2/PHASE2.md)를 따른다. 실제 C++ 빌드·ROS 통합·주행 및 지연은 이 체크리스트 작성으로 수행된 것이 아니다.
