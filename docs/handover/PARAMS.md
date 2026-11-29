# 파라미터와 적용값

아래 기본값은 CPU 소스 `MPPIParams` 자체의 값으로 실험 덮어쓰기와 다르다. 항목 주석과 사용 분기는 원본이 최종 기준이다. 가중치의 물리 단위는 비용 정의에 따른다.

| 이름 | 소스 기본값 | 단위 | 의미 | 코드 위치 |
|---|---:|---|---|---|
| `horizon` | `30` | 무차원 또는 항별 단위 | 스텝 수 (horizon * dt = 1.5 s) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:14#horizon` |
| `dt` | `0.05` | 초 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:15#dt` |
| `samples` | `1024` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:16#samples` |
| `lam` | `1.0` | 무차원 또는 항별 단위 | 온도 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:17#lam` |
| `sigma_steer` | `0.12` | rad | rad | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:18#sigma_steer` |
| `sigma_accel` | `2.5` | m/s² | m/s^2 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:19#sigma_accel` |
| `noise_knots` | `6` | 무차원 또는 항별 단위 | 잡음 매듭점 수 (호라이즌 전체에 균등 배치) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:20#noise_knots` |
| `exploration_fraction` | `0.0` | 무차원 또는 항별 단위 | opt-in: candidates independent of the warm start | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:21#exploration_fraction` |
| `wheelbase` | `0.33` | m | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:23#wheelbase` |
| `steer_max` | `0.4189` | rad | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:24#steer_max` |
| `steer_rate_max` | `3.2` | rad/s | rad/s (시뮬레이터 sv_max) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:25#steer_rate_max` |
| `model_st_substeps` | `0` | 무차원 또는 항별 단위 | 1 이상이면 gym ST 모델 롤아웃(스텝당 서브스텝 수, 2 이상 권장). 0이면 기존 운동학 모델 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:26#model_st_substeps` |
| `yaw_understeer` | `0.0` | 무차원 또는 항별 단위 | 요레이트 이득 = max(1 - 이 값 * v, 0.5). 0이면 순수 운동학(기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:27#yaw_understeer` |
| `v_max` | `10.0` | m/s | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:28#v_max` |
| `a_max` | `8.0` | m/s² | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:29#a_max` |
| `half_width` | `0.155` | m | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:30#half_width` |
| `half_length` | `0.29` | m | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:31#half_length` |
| `w_d` | `10.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:33#w_d` |
| `w_heading` | `2.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:34#w_heading` |
| `w_speed` | `1.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:35#w_speed` |
| `w_speed_under` | `-1.0` | 무차원 또는 항별 단위 | 0 이상이면 v가 목표보다 낮을 때의 속도 가중치(비대칭). -1이면 대칭(기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:36#w_speed_under` |
| `vref_gain` | `1.0` | 무차원 또는 항별 단위 | 속도 항의 목표 속도 배율(1.0 = 기존 동작, a_lat 항은 영향 없음) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:37#vref_gain` |
| `a_lat_max` | `6.0` | m/s² | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:38#a_lat_max` |
| `w_alat` | `5.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:39#w_alat` |
| `w_alat_car` | `20.0` | 무차원 또는 항별 단위 | 차량 자체 횡가속도(v^2·tan(steer)/L) 한계 초과 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:40#w_alat_car` |
| `w_bounds` | `500.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:41#w_bounds` |
| `wall_hit_w` | `0.0` | 무차원 또는 항별 단위 | >0이면 차체가 경계를 실제로 넘는 롤아웃 스텝에 고정 페널티(0=기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:42#wall_hit_w` |
| `bounds_margin` | `0.1` | m | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:43#bounds_margin` |
| `obs_margin_s` | `0.4` | m | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:44#obs_margin_s` |
| `obs_margin_d` | `0.25` | m | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:45#obs_margin_d` |
| `w_collision` | `1000.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:46#w_collision` |
| `w_near` | `30.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:47#w_near` |
| `obs_inflate` | `0.0` | 무차원 또는 항별 단위 | m, >0이면 충돌 판정 박스를 장애물 사방으로 이만큼 키움(0=기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:48#obs_inflate` |
| `ttc_threshold` | `1.5` | 초 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:49#ttc_threshold` |
| `w_ttc` | `20.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:50#w_ttc` |
| `w_terminal` | `0.0` | 무차원 또는 항별 단위 | 호라이즌 마지막 스텝의 추종 비용(d, 헤딩)에 곱할 배수. 0이면 기존 동작 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:51#w_terminal` |
| `pp_fraction` | `0.0` | 무차원 또는 항별 단위 | 후보 중 PP 조향 열 + 잡음으로 대체할 비율 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:53#pp_fraction` |
| `pp_ld_min` | `0.8` | 무차원 또는 항별 단위 | 전방주시거리 하한 (m) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:54#pp_ld_min` |
| `pp_ld_gain` | `0.25` | 무차원 또는 항별 단위 | 전방주시거리 = max(pp_ld_min, pp_ld_gain * v) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:55#pp_ld_gain` |
| `offset_fraction` | `0.0` | 무차원 또는 항별 단위 | 후보 중 경로 오프셋 따라가기 조향 열로 대체할 비율 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:57#offset_fraction` |
| `offset_max` | `1.0` | 무차원 또는 항별 단위 | 최대 횡 오프셋 (m), -max..+max를 offset_n개로 나눔 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:58#offset_max` |
| `offset_n` | `6` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:59#offset_n` |
| `offset_only_obstacles` | `1` | 무차원 또는 항별 단위 | 1이면 장애물이 보일 때만 사용 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:60#offset_only_obstacles` |
| `speed_profile_mode` | `0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:62#speed_profile_mode` |
| `profile_a_lat` | `6.0` | m/s² | 곡률 제한 속도 sqrt(a_lat//kappa/) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:63#profile_a_lat` |
| `profile_a_dec` | `4.0` | m/s² | 앞 구간 제한 속도에 맞춰 줄이는 감속도 (m/s^2) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:64#profile_a_dec` |
| `profile_dist` | `12.0` | 무차원 또는 항별 단위 | 내다보는 거리 (m) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:65#profile_dist` |
| `profile_brake_thr` | `1.0` | 무차원 또는 항별 단위 | 모드 2: MPPI 계획 가속도가 -이 값보다 낮으면 계획 속도와 min | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:66#profile_brake_thr` |
| `profile_a_acc` | `4.0` | m/s² | 프로파일 속도 명령으로 허용하는 가속도 (m/s^2, 명령 = v + a/k_accel 이하) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:67#profile_a_acc` |
| `side_pref_w` | `0.0` | 무차원 또는 항별 단위 | 통과 쪽 선호 비용 가중치(0=기존 동작). 장애물이 앞 side_pref_window m 안이면 여유 큰 쪽으로 끌고 w_d를 그만큼 줄임 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:68#side_pref_w` |
| `side_pref_window` | `6.0` | 무차원 또는 항별 단위 | m | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:69#side_pref_window` |
| `side_pref_extra` | `0.15` | 무차원 또는 항별 단위 | m, 목표 d = 장애물 가장자리 ± (half_width + obs_margin_d + extra) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:70#side_pref_extra` |
| `side_pref_clip` | `0` | 무차원 또는 항별 단위 | 1이면 통과 목표 d를 각 스텝에서 차가 있는 위치의 트랙 경계(차폭+bounds_margin 안쪽)로 제한(0=기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:71#side_pref_clip` |
| `side_keep` | `0` | 무차원 또는 항별 단위 | 1이면 한 번 고른 통과 쪽을 유지(히스테리시스)하고 인식에서 사라져도 side_keep_ttl 동안 기억(side_pref_w>0 필요). 0=기존 동작 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:72#side_keep` |
| `side_keep_ttl` | `1.5` | 초 | s | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:73#side_keep_ttl` |
| `side_hyst` | `0.3` | 무차원 또는 항별 단위 | m, 기억한 쪽보다 반대쪽 여유가 이만큼 더 커야 바꿈 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:74#side_hyst` |
| `grp_plan` | `0` | 무차원 또는 항별 단위 | 1이면 보이는 장애물을 묶어 좌/우 통과 조합을 지도 정보로 계획하고 목표 d 프로파일을 추종 기준선·PP 가이드에 씀(0=기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:75#grp_plan` |
| `grp_range` | `9.0` | m | m, 차 앞 이 거리 안의 장애물만 묶음 대상 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:76#grp_range` |
| `grp_gap` | `4.0` | m | m, 장애물 사이 s 간격이 이 이하면 같은 묶음 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:77#grp_gap` |
| `grp_c_pref` | `0.25` | m | m, 차체 가장자리와 장애물 사이 선호 여유 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:78#grp_c_pref` |
| `grp_c_min` | `0.1` | m | m, 이보다 좁으면 그 쪽은 불가 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:79#grp_c_min` |
| `grp_kappa_max` | `1.1` | 무차원 또는 항별 단위 | 1/m, 경로 곡률 허용(R_min 0.74 m의 한계 1.35의 약 80%) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:80#grp_kappa_max` |
| `grp_shift_ay` | `6.0` | m/s² | m/s^2, 횡이동에 쓰는 횡가속 허용 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:81#grp_shift_ay` |
| `grp_release` | `3.0` | m | m, 묶음을 지난 뒤 기준선으로 복귀하는 거리 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:82#grp_release` |
| `grp_clip` | `0` | 무차원 또는 항별 단위 | 1이면 전환 경로 전체를 벽 여유 안으로 제한(전환 시작 지연, 불가 조합 탈락). 0=기존 grp_plan | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:83#grp_clip` |
| `grp_clip_margin` | `0.1` | 무차원 또는 항별 단위 | m, 차 중심이 벽 접촉 한계에서 떨어질 최소 거리 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:84#grp_clip_margin` |
| `grp_switch` | `0` | 무차원 또는 항별 단위 | 1이면 기억된 쪽이 크게 불리할 때(비용 차 > grp_switch_margin) 기억을 버리고 재선택 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:85#grp_switch` |
| `grp_switch_margin` | `2.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:86#grp_switch_margin` |
| `grp_clearance` | `0` | 무차원 또는 항별 단위 | 1이면 조합 비용에 전환 경로 전체 최소 여유 부족 벌점(큰 가중)을 더한다 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:87#grp_clearance` |
| `grp_cl_thr` | `0.15` | 무차원 또는 항별 단위 | m | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:88#grp_cl_thr` |
| `grp_cl_w` | `1000.0` | 무차원 또는 항별 단위 | 여유 부족 1 m당 비용 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:89#grp_cl_w` |
| `grp_switch_lock` | `0.0` | 무차원 또는 항별 단위 | m, 기억된 쪽의 장애물이 이 거리 안이면 쪽 전환 금지(진동 방지). 0=잠금 없음 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:90#grp_switch_lock` |
| `obs_fallback` | `0` | 무차원 또는 항별 단위 | 1이면 장애물이 보일 때 운동학 모델·기본 잡음으로 되돌림(0=기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:91#obs_fallback` |
| `obs_yaw_understeer` | `0.05` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:92#obs_yaw_understeer` |
| `obs_sigma_steer` | `0.12` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:93#obs_sigma_steer` |
| `obs_sigma_accel` | `2.5` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:94#obs_sigma_accel` |
| `w_dsteer_curv` | `0.0` | 무차원 또는 항별 단위 | 고곡률에서만 조향 변화율 비용을 w_dsteer*(1+이 값*/kappa/)로 올림(0=기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:95#w_dsteer_curv` |
| `sigma_curv_gain` | `0.0` | 무차원 또는 항별 단위 | 고곡률에서 조향 잡음을 1/(1+이 값*/kappa/)배로 줄임(0=기존 동작) | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:96#sigma_curv_gain` |
| `w_dsteer` | `20.0` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:97#w_dsteer` |
| `w_daccel` | `0.05` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:98#w_daccel` |
| `ttc_floor` | `0.5` | 초 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:100#ttc_floor` |
| `shield_speed` | `0.0` | m/s | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:101#shield_speed` |
| `speed_step` | `1` | 무차원 또는 항별 단위 | 원본 필드와 적용 분기 참조 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:103#speed_step` |

## 노드와 정지 해소 추가 설정

| 이름 | 소스 기본값 | 단위 | 의미 | 코드 위치 |
|---|---:|---|---|---|
| `control_rate` | `40.0` | Hz | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:31#control_rate` |
| `raw_obstacles` | `0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:33#raw_obstacles` |
| `raw_confirm_frames` | `3` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:34#raw_confirm_frames` |
| `raw_min_size` | `0.08` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:35#raw_min_size` |
| `cond_decel` | `0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:38#cond_decel` |
| `cd_a_dec` | `2.5` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:39#cd_a_dec` |
| `cd_margin` | `0.8` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:40#cd_margin` |
| `cd_vmin` | `1.5` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:41#cd_vmin` |
| `cd_lat` | `0.8` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:42#cd_lat` |
| `k_accel` | `4.755` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:45#k_accel` |
| `k_brake` | `19.02` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:46#k_brake` |
| `state_timeout` | `0.5` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:47#state_timeout` |
| `seed` | `0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:48#seed` |
| `delay_comp_s` | `0.0` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:50#delay_comp_s` |
| `steer_lpf_alpha` | `1.0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:51#steer_lpf_alpha` |
| `speed_lookahead_steps` | `0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:52#speed_lookahead_steps` |
| `speed_lookahead_vmin` | `0.0` | m/s | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:53#speed_lookahead_vmin` |
| `start_cap_s` | `0.0` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:54#start_cap_s` |
| `start_speed_cap` | `3.0` | m/s | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:55#start_speed_cap` |
| `unstick_s` | `0.0` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:57#unstick_s` |
| `unstick_hold_s` | `2.0` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:58#unstick_hold_s` |
| `unstick_speed` | `1.0` | m/s | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:59#unstick_speed` |
| `shield_stop_dist` | `0.0` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:62#shield_stop_dist` |
| `shield_fix` | `0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:63#shield_fix` |
| `shield_stuck_escape` | `0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:64#shield_stuck_escape` |
| `escape_hold_s` | `2.0` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:70#escape_hold_s` |
| `escape_stationary_s_max` | `0.05` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:71#escape_stationary_s_max` |
| `escape_v_max` | `0.1` | m/s | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:72#escape_v_max` |
| `escape_accel_min` | `1.0` | m/s² | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:73#escape_accel_min` |
| `escape_ttc_min` | `0.08` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:74#escape_ttc_min` |
| `escape_ahead_min` | `0.4` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:75#escape_ahead_min` |
| `escape_corridor_min` | `0.4` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:76#escape_corridor_min` |
| `escape_wall_min` | `0.03` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:77#escape_wall_min` |
| `escape_pred_gap_min` | `0.35` | m | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:78#escape_pred_gap_min` |
| `escape_speed` | `0.3` | m/s | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:79#escape_speed` |
| `escape_speed_min` | `0.1` | m/s | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:80#escape_speed_min` |
| `escape_predict_s` | `0.1` | 초 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:81#escape_predict_s` |
| `vis_cap_scale` | `1.0` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:86#vis_cap_scale` |
| `vis_cap_file` | `` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:88#vis_cap_file` |
| `log_path` | `` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:95#log_path` |
| `profile_path` | `` | 無次元 또는 항별 단위 | 노드 설정 또는 해당 조건의 임계값 | `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:97#profile_path` |

노드 파라미터의 기본값과 실제 읽는 위치는 `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:25#__init__`에 있다. 주요 값은 control_rate 40 Hz, k_accel 4.755, k_brake 19.02, lookahead 0, LPF 1, raw 0, cond_decel 0, shield_stuck_escape 0이다. 정지 해소 설정 기본은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/stuck_release.py:10#EscapeConfig`에서 확인한다.

## 실제 실행 인자

아래는 `work/1/lab_diag_results_20261127_172859_1894906_copy_20261127_180207_760301/copies/LAB_ST_2031_o3_B/args.json`의 `--mppi-params` 전체다. Berlin, PF, 장애물 seed 2031, 3개, 10랩, 180초, scale 0.7, controller seed 2026이다. 진단 사본의 `gpu`, `diag_log`는 CPU 원본 MPPIParams 필드가 아니다. 명령줄에 별도로 k-brake 7.0, k-accel 2.4가 있으며 덮어쓰기의 6.0, 2.5와 충돌하므로 실행 산출 `extra_params.yaml`과 적용 로그로 우선순위를 확인한다.

```text
bounds_margin=0.25,steer_lpf_alpha=0.5,speed_lookahead_steps=6,k_accel=2.5,k_brake=6.0,pp_fraction=0.25,a_lat_max=8.0,w_speed=2.0,exploration_fraction=0.2,shield_speed=1.5,speed_lookahead_vmin=1.0,w_near=30.0,obs_margin_d=0.4,w_d=30.0,yaw_understeer=0.0,model_st_substeps=2,sigma_curv_gain=3.0,sigma_steer=0.08,sigma_accel=1.0,raw_obstacles=1,raw_confirm_frames=3,raw_min_size=0.0,grp_plan=1,grp_clearance=1,grp_switch=1,grp_switch_lock=3.0,shield_stuck_escape=1,gpu=0,samples=1024,diag_log=1
```

| 항목 | 상태 | 판단 |
|---|---|---|
| shield_stuck_escape | 확정 범위, 실험 ON | 소스 기본 OFF 및 안전 관문 유지. 모든 정지를 해소한다는 뜻 아님 |
| 제어기 seed 2026 | 확정 | 장애물 seed와 별개 |
| 실험 scale 0.7 | 현재 기준 | 추가 튜닝 가능, 성능 목표 충족은 미확정 |
| grp_c_pref, grp_c_min | 2038 적용 로그 기준 0.25, 0.10 m | 다른 실행은 별도 확인하고 값 변경 결과를 기록 |

speed_scaler의 `global_limit`은 기준 경로의 속도 프로필을 배율로 낮추는 외부 경로이며 MPPI 속도비용의 `w_speed`, `vref_gain`, `v_max`, 차량 명령의 `k_accel`, `k_brake`와 서로 다른 파라미터다. `scale=0.7`을 이득이나 `v_max`에 한 번 더 곱하지 않는다. 실제 전달된 scaled waypoint와 런 설정을 확인한다.

speed_step은 재롤아웃 best[0, speed_step, 3]에서 MPPIResult.speed를 계산할 때만 쓰며 노드의 /drive 속도 결정은 그 반환값을 읽지 않는다. 길이 horizon+1인 축의 유효 Python 인덱스는 -(horizon+1)부터 horizon까지이며 그 밖은 IndexError다. 노드 기본 seed는 0이고 위 실험 제어기 seed는 2026이다.

## 보관 ST 실행의 설정 대조

대상은 work/r5의 LAB_ST_2038_o3_B. args.json과 run/extra_params.yaml의 값은 일치한다. 코드 기본값 < launch 설정 < --mppi-params 순으로 적용하며 명령행 k_accel=2.4, k_brake=7.0은 각각 2.5, 6.0으로 덮인다. 아래 실험 열은 2038 설정 파일 기준이다. 같은 2038 실행의 run/mppi.log 7행에서 MPPIParams 및 k_accel, k_brake, steer_lpf_alpha, speed_lookahead_steps의 적용을 직접 확인했다. 해당 로그에 없는 raw 및 정지 해소 노드 설정은 실제 적용 로그로 확인되지 않았다. gpu와 diag_log는 진단 패키지 전용이다.

| 이름 | 소스 기본값 | 실험 설정값 | 단위 |
|---|---:|---:|---|
| bounds_margin | 0.1 | 0.25 | m |
| steer_lpf_alpha | 1.0 | 0.5 | 무차원 |
| speed_lookahead_steps | 0 | 6 | 스텝 |
| k_accel | 4.755 | 2.5 | 1/s |
| k_brake | 19.02 | 6.0 | 1/s |
| pp_fraction | 0.0 | 0.25 | 무차원 또는 비용 가중치 |
| a_lat_max | 6.0 | 8.0 | m/s² |
| w_speed | 1.0 | 2.0 | 무차원 또는 비용 가중치 |
| exploration_fraction | 0.0 | 0.2 | 무차원 또는 비용 가중치 |
| shield_speed | 0.0 | 1.5 | m/s |
| speed_lookahead_vmin | 0.0 | 1.0 | m/s |
| w_near | 30.0 | 30.0 | 무차원 또는 비용 가중치 |
| obs_margin_d | 0.25 | 0.4 | m |
| w_d | 10.0 | 30.0 | 무차원 또는 비용 가중치 |
| yaw_understeer | 0.0 | 0.0 | 무차원 또는 비용 가중치 |
| model_st_substeps | 0 | 2 | 개 |
| sigma_curv_gain | 0.0 | 3.0 | 무차원 또는 비용 가중치 |
| sigma_steer | 0.12 | 0.08 | rad |
| sigma_accel | 2.5 | 1.0 | m/s² |
| raw_obstacles | 0 | 1 | 무차원 또는 비용 가중치 |
| raw_confirm_frames | 3 | 3 | 프레임 |
| raw_min_size | 0.08 | 0.0 | m |
| grp_plan | 0 | 1 | 무차원 또는 비용 가중치 |
| grp_clearance | 0 | 1 | 무차원 또는 비용 가중치 |
| grp_switch | 0 | 1 | 무차원 또는 비용 가중치 |
| grp_switch_lock | 0.0 | 3.0 | m |
| shield_stuck_escape | 0 | 1 | 무차원 또는 비용 가중치 |
| gpu | 해당 없음 | 0 | 무차원 또는 비용 가중치 |
| samples | 1024 | 1024 | 개 |
| diag_log | 해당 없음 | 1 | 무차원 또는 비용 가중치 |

escape 세부 파라미터는 shield_stuck_escape가 ON일 때만 선언하며 별도 override가 없으면 node.py와 EscapeConfig의 기본값을 쓴다. seed는 이 실행 args.json의 controller_seed=2026이며 노드 기본은 0이다.

설정 확인 경로: `work/r5/diag4_results_20261127_194805_1894906_copy_20261127_223511_595154/runs/LAB_ST_2038_o3_B/args.json` 및 같은 실행의 `run/extra_params.yaml`. 적용 로그는 같은 실행의 `run/mppi.log` 7행이다. 별도 smoke 로그와 혼동하지 않는다. 설정 파일상의 값과 실제 로그 관측은 위와 같이 구분한다. 노드 raw 및 escape 세부값은 해당 로그에서 관측하지 못했으므로 적용 완료라고 단정하지 않는다. 진단 플래그는 실행별로 확인하며 표의 diag_log=1을 모든 실행에 일반화하지 않는다. 비율은 통상 0 이상 1 이하로 사용하며 개수와 step은 정수다. escape의 엄격한 설정 검증은 ALGORITHM의 정지 해소 표를 따른다. 일반 가중치 단위는 곱하는 비용 항에 따라 달라 일괄 무차원으로 단정하지 않는다.
