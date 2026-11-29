# 제어 알고리즘

아래 표기는 프로젝트 루트 기준 실제 Python 파일, 한 줄 및 해당 줄의 함수 이름이다. 재현 대상은 40 Hz 콜백이며 MPPI dt=0.05초와 다르다.

## 입력과 시간

`tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:206#control_cb`에서 PF 기반 pose `(x,y,yaw)`, odom 속도 `max(v,0)`, 추정 조향과 장애물을 읽는다. pose가 0.5초 이상 오래되면 0 명령이다. `tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:139#waypoints_cb`의 scaled raceline은 Track에서 간격 약 0.1m로 보간하고 좌우 폭과 곡률을 계산한다. 장애물 `M×6 = [s_start,s_end,d_right,d_left,vs,vd]`은 track의 진행 방향 s와 왼쪽 양의 d다. raw 장애물은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/raw_confirm.py:33#update`로 프레임 연관·확정하고 `tables/archive_1127/pkg_h4_stuck/mppi_racer/raw_confirm.py:82#merge_obstacles`로 추적 결과를 우선해 합친다. `tables/archive_1127/pkg_h4_stuck/mppi_racer/track.py:45#project`는 이전 인덱스 주변 최근접점을 사용한다.

## 후보와 그룹 계획

`tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:329#step`은 시간 누적이 dt 이상일 때만 이전 `u`를 한 칸 당기며 마지막 행을 반복한다. `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:141#_sample_noise`는 `normal(K, knots, 2)`을 한 번 뽑아 조향과 가속 표준편차를 곱하고 시간축 선형 보간, 후보 0을 0으로 덮는다. σ조향은 `1/(1+sigma_curv_gain*max|kappa|)` 배다. 마지막 `min(K-1,int(K*exploration_fraction))`개는 warm start 없이 노이즈만 쓴다. 그 다음 마지막 `min(K-1,int(K*pp_fraction))`개 조향만 PP 계획과 해당 잡음으로 교체하고 가속도는 이전 후보 값을 유지하므로 탐색 구간과 겹칠 수 있다. 선택 offset 후보는 앞쪽 일부를 나중에 덮는다. 모든 조향과 가속을 각각 ±steer_max, ±a_max로 clip한다.

`tables/archive_1127/pkg_h4_stuck/mppi_racer/group_plan.py:96#plan`은 전방 장애물을 거리로 묶고 좌우 조합과 여유·곡률·전이 비용을 평가하며 선택 유지와 전환 잠금을 적용한다. 결과 d 참조를 `tables/archive_1127/pkg_h4_stuck/mppi_racer/group_plan.py:259#dref_profile`로 보간하여 추종 비용과 PP 안내에 사용한다. `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:158#pp_steering_plan`은 `Ld=max(pp_ld_min, pp_ld_gain*v)`, `delta=atan2(2*L*sin(alpha), Ld)`를 사용하고 조향 속도를 제한하며 예상 위치를 진행시킨다. 세부 조합의 거부와 tie 처리는 원본을 따른다.

## 롤아웃과 비용

`tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:219#_rollout`은 `model_st_substeps>0`이면 `tables/archive_1127/pkg_h4_stuck/mppi_racer/model.py:54#rollout_st`의 single-track 타이어 모델을 선택한다. 실험 2 서브스텝은 각 dt를 둘로 나누는 Euler 적분이다. 속도 0.5 m/s 미만은 운동학 모드이며 그 이상은 yaw rate와 slip을 포함한다. 초기 yaw rate와 slip은 자전거 정상상태 추정이다. ST 상수와 정확한 미분식은 해당 함수와 `ST_PARAMS`가 기준이다. 0이면 `tables/archive_1127/pkg_h4_stuck/mppi_racer/model.py:5#rollout_with_steering_lag`의 `x+=v*cos(yaw)*dt`, `y+=v*sin(yaw)*dt`, `yaw+=v*tan(delta)/L*dt`, `v=clip(v+a*dt,0,v_max)` 및 조향 변화 제한을 쓴다.

`tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:273#_stage_costs`에서 매 후보와 각 스텝을 Frenet에 투영하고 다음을 더한다. 단 `d_ref`는 그룹 계획이 없으면 0이다.

| 항 | 식과 가중치 |
|---|---|
| 추종 | `w_d*(d-d_ref)^2 + w_heading*wrap(yaw-psi_ref)^2` |
| 속도·횡가속 | `w_speed*(v-v_ref*vref_gain)^2 + w_alat*max(v^2*abs(kappa)-a_lat_max,0)^2`; `w_speed_under`가 0 이상이면 미달 구간에 대체 |
| 차량 횡가속 | `w_alat_car*max(v_prev^2*abs(tan(steer))/wheelbase-a_lat_max,0)^2` |
| 경계 | `w_bounds*(max(d-(left-half_width-margin),0)+max(-d-(right-half_width-margin),0))^2`; 선택 `wall_hit_w`는 실제 벽 넘음 고정 벌점 |
| 장애물 | 종방향 `gap_s=max(ahead,behind)`가 `obs_margin_s` 미만일 때 `w_near*clip(1-gap_d/obs_margin_d,0,1)^2`, 겹침에 `w_collision`; 각 장애물 합 |
| TTC | `w_ttc*clip(1-TTC/ttc_threshold,0,1)^2` |
| 부드러움 | 최초 항은 `prev_u`, 나머지는 직전 후보 스텝과의 차를 사용해 `w_dsteer*(Δsteer)^2+w_daccel*(Δaccel)^2`를 시간 합. 곡률 가중을 적용할 수 있음 |

`w_terminal`은 마지막 스텝의 추종 비용을 추가로 곱하며 선택 side preference는 `tables/archive_1127/pkg_h4_stuck/mppi_racer/costs.py:138#side_pref_cost`와 원본 분기를 따른다. 종방향·횡방향 간격은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/costs.py:43#obstacle_gaps`, 정확한 근접 벌점은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/costs.py:63#obstacle_cost`이다. 충돌 여부와 근접 비용은 별개다.

후보별 `J=sum(stage)+smooth`, `w=exp(-(J-min(J))/lam)`, `w/=sum(w)`, `u=sum(w*candidate)`다. `tables/archive_1127/pkg_h4_stuck/mppi_racer/mppi.py:329#step`은 평균 제어열 계산 직후 첫 입력을 `prev_u`로 저장하고 그 다음 평균 제어열을 다시 롤아웃한다. 최소 비용 후보 자체를 선택하지 않는다.

## shield와 정지 해소

`tables/archive_1127/pkg_h4_stuck/mppi_racer/costs.py:72#time_to_collision`: 같은 횡영역이고 앞 간격이 양수이며 접근 상대속도 `v-vs>0.001`이면 `ahead/(v-vs)`, 이미 종횡 겹치면 0, 그 외 inf다. 평균 제어열 롤아웃의 전 스텝 최소 TTC가 `ttc_floor` 미만이면 shield다. `tables/archive_1127/pkg_h4_stuck/mppi_racer/costs.py:104#shield_command` 기본 fix=0은 `min(v,shield_speed)`이고 fix=1은 `v<shield_speed`에서 `min(shield_speed,max(v,v_plan))`이다.

`tables/archive_1127/pkg_h4_stuck/mppi_racer/stuck_release.py:57#consider`는 shield 중, 장애물 존재, 강제 정지 아님, 유한 accel≥1.0, 이전 명령과 실속도 ≤0.1, 이동 s≤0.05m, 2초 유지 및 `0.08≤TTC<ttc_floor`일 때 후보 진입한다. 시간 역행·0.15초 초과 공백, shield 해제, 조건 실패, 활성 중 속도≥0.30 등은 리셋한다. `tables/archive_1127/pkg_h4_stuck/mppi_racer/stuck_release.py:103#_safe`는 앞쪽 겹침 상자와 0.4m 이상 간격, 한쪽 통로 0.4m 이상, 현재 및 0.1초 자전거 예측 중 벽 0.03m, 예측 상자 간격 0.35m 이상을 확인한다. 속도 0.30부터 0.10까지 5개를 시험하며 일부 예측 실패만 다음 속도로 시도한다. 이는 완전한 충돌 안전 보장이 아니며 shield 밖 정지는 다루지 않는다.

## 최종 명령 순서

`tables/archive_1127/pkg_h4_stuck/mppi_racer/node.py:206#control_cb`의 실제 분기는 다음과 같다. shield일 때 `shield_command` → 선택 `shield_stop_dist` 강제 0 → 선택 정지 해소 `max(speed,creep)`이고 일반 speed_command와 lookahead는 거치지 않는다. shield가 꺼지면 정지 해소를 reset한 후 다음을 순서대로 적용한다.

1. `tables/archive_1127/pkg_h4_stuck/mppi_racer/command.py:25#speed_command`: `clip(v+accel/(k_accel if accel≥0 else k_brake),0,v_max)`.
2. lookahead 활성 시 `clip(traj[n,v],0,v_max)`로 교체, `v<speed_lookahead_vmin`이면 직전 speed_command와 최댓값.
3. 선택 speed_profile은 `min_i sqrt(min(v_ref_i,sqrt(profile_a_lat/max(abs(kappa_i),0.001)))^2+2*profile_a_dec*distance_i)`를 가감속 한계로 clip하고 장애물 또는 모드 2의 강한 제동이면 기존 명령과 최솟값, 아니면 교체한다.
4. 두 분기 공통으로 선택 conditional deceleration은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/cond_decel.py:9#cond_decel_cap`의 `sqrt(2*cd_a_dec*max(ahead-cd_margin,0))+cd_vmin`과 min, visibility cap은 지도 보간 상한과 min, 단순 unstick은 일정 정지 후 일정 시간 max, start cap은 출발 시간에 min을 차례로 적용한다. unstick이 앞선 제한을 다시 올릴 수 있으므로 옵션 조합이 중요하다.
5. 최종 속도를 정지 해소기에 observe하고 발행한다. 조향은 `tables/archive_1127/pkg_h4_stuck/mppi_racer/command.py:35#lowpass`의 `prev+alpha*(new-prev)` 후 ±steer_max로 제한한다.

## 수치와 난수

NumPy 배열은 기본 float64, `inf` TTC는 유효 충돌 예측 없음의 정상 상태다. 소스는 최소 비용을 빼 exp overflow를 줄이지만 모든 비용 inf 또는 NaN의 일반 복구 처리는 없다. 이를 이미 처리한다고 가정하지 말고 C++에서 정책을 정하면 동작 변경으로 기록한다. λ는 양수여야 한다. JSON은 비유한 값을 문자열로 저장한다. `default_rng(2026)`의 정규 난수는 호출 한 번에 K×knots×2개를 소비하고 후보 0도 뽑은 뒤 버린다. 동일 seed라도 C++ 정규 난수와 비트 동일을 보장하지 않는다. 비트 비교에는 저장 잡음 또는 동일 NumPy RNG 알고리즘과 소비 순서를 사용한다.


## 트랙과 raw 장애물 상세

폐곡선에 첫 점을 이어 누적 현 길이를 구한다. n=round(length/0.1), spacing=length/n, s=i·spacing이다. x,y는 주기 cubic spline, 속도와 폭은 선형 보간이다. 1차 미분을 (x′,y′), 2차 미분을 (x″,y″)라 하면 ψ=atan2(y′,x′), κ=(x′y″−y′x″)/(x′²+y′²)^(3/2)다. 초기 최근접은 전체 argmin, 이후 hint−3부터 hint+12까지 modulo n 검색하며 동점은 첫 후보다. 선택점과의 차 (dx,dy)로 s=(idx·spacing+dx cosψ+dy sinψ) modulo length, d=−dx sinψ+dy cosψ다. 최단 부호 거리는 (a−b+length/2) modulo length−length/2다. 왼쪽 차체 벽 여유는 왼쪽 폭−half_width−d, 오른쪽은 오른쪽 폭−half_width+d다.

raw는 크기 max(s1−s0,dl−dr)가 min_size 이상 max_size 이하이고 중심이 경계 여유 안인 것만 수용한다. 각 프레임에서 미사용 후보 중 트랙 래핑 중심 거리 최소가 0.5m 미만인 것을 연관하고 동점은 기존 순서다. 미확정에서 공백 >0.1초면 횟수 초기화, 갱신 값은 1/min(n,10) 비율로 평균한다. n≥3이면 확정, 마지막 관측 후 >1초 또는 차량이 확정 상자를 >2m 지나면 제거한다. 미확정은 공백 >0.2초에 제거한다. 확정 raw 속도는 0이며 |Δs|<1m, |Δd|<0.7m인 추적 발행과 겹치면 추적 발행을 우선한다.

## 정지 해소 판정 표

| 단계 | 비교와 동작 |
|---|---|
| 시간 | now≤이전 시각 또는 간격 >0.15초면 reset |
| 공통 | shield 해제, forced_stop, 장애물 없음, 비유한 accel 또는 accel<1이면 reset |
| 비활성 진입 | v≤0.10, 직전 발행 명령≤0.10, TTC<ttc_floor, 2초 이상 유지. 기준 s에서 이동 절댓값 >0.05m면 타이머 재시작 |
| 활성 유지 | v≥0.30이면 reset. TTC는 유한하고 ≥0.08이어야 하며 실패하면 활성 상태 reset |
| 현재 기하 | 벽 여유 ≥0.03, 0<ahead<4인 같은 차선 겹침 상자 필수, 그중 최근접 ahead≥0.40, 전체 상자와 최근접 거리≥0.40, 모든 전방 상자에 대해 한쪽 통로 ≥0.40 |
| 예측 | 0.10초 자전거 예측의 매 소단계 벽 여유 ≥0.03, 움직이는 모든 상자와 거리 ≥0.35 |
| 재시도 | 0.30, 0.25, 0.20, 0.15, 0.10 순으로 시험. predicted_wall 또는 predicted_gap만 다음 속도 재시도, 나머지 실패는 중단 후 reset |

escape ON은 shield_fix=0이 필수다. 0<escape_speed_min≤escape_speed≤shield_speed, 0<escape_ttc_min<ttc_floor 등 설정을 검증하므로 기본 shield_speed=0과 escape ON은 실패한다. 실험은 shield_speed=1.5다.

## ROS 입출력 계약

| 토픽 | 메시지와 입력 필드 |
|---|---|
| /global_waypoints_scaled | f110_msgs/WpntArray: wpnts의 x_m,y_m,vx_mps,d_left,d_right. 4개 미만 무시, 첫 끝점 거리 <0.001m면 중복 끝점 제거 |
| /car_state/pose | geometry_msgs/PoseStamped: position x,y와 quaternion x,y,z,w. 수신시 monotonic 시각 저장 |
| /car_state/odom | nav_msgs/Odometry: twist.twist.linear.x |
| /perception/obstacles | f110_msgs/ObstacleArray: s_start,s_end,d_right,d_left,vs,vd,is_static. 정적이면 vs=vd=0 |
| /perception/detection/raw_obstacles | 같은 형식, raw 기능 ON일 때 구독. 위치 4필드만 사용 |
| /drive | ackermann_msgs/AckermannDriveStamped: steering_angle, speed, ROS clock stamp와 frame_id base_link |

기본 제어 주기 40Hz. 경로, pose, odom 중 하나라도 없으면 발행하지 않는다. pose 수신 이후 monotonic 경과가 state_timeout 0.5초를 초과하면 조향과 속도 0을 발행한다. odom과 장애물의 별도 timeout은 없다.


## ST 상태와 적분 상세

상태는 x,y,ψ,v,δ,r,β이며 r은 yaw rate, β는 slip이다. L=lf+lr, g=9.81, Af=g·lr−a·h, Ar=g·lf+a·h, vs=max(v,0.5)이다. 상수는 μ=1.0489, Csf=4.718, Csr=5.4562, lf=0.15875, lr=0.17145, h=0.074, m=3.47, I=0.04712, v_switch=7.319, 모델 a_max=9.51이다. 초기 r=v·tan(δ)/L, β=atan(lr·tan(δ)/L)다.

각 dt를 model_st_substeps개로 나눈 hs에서 목표 조향을 ±steer_max로 제한하고 조향 속도 sv=clip((target−δ)/hs,±steer_rate_max), 가속 명령을 모델 ±9.51로 제한한다. v>v_switch에서 양의 가속 상한은 9.51·v_switch/max(v,0.001)이다. MPPI 후보는 앞서 ±a_max로 제한한다. v≥0.5에서는 x′=v cos(ψ+β), y′=v sin(ψ+β), ψ′=r이고 다음과 같다.

    r′ = −μm(lf² Csf Af + lr² Csr Ar)r/(vs I L) + μm(lr Csr Ar − lf Csf Af)β/(I L) + μm lf Csf Af δ/(I L)
    β′ = [μ(Csr Ar lr − Csf Af lf)/(vs² L) − 1]r − μ(Csr Ar + Csf Af)β/(vs L) + μ Csf Af δ/(vs L)

v<0.5에서는 x′=v cosψ, y′=v sinψ, ψ′=v tanδ/L, r′=a tanδ/L+v sv/(L cos²δ), β′=0이다. 모든 미분값을 서브스텝 시작 상태로 계산해 Euler 갱신하며 δ=clip(δ+hs·sv,±steer_max), v=clip(v+hs·a,0,v_max)다.

## 그룹 계획 상세

장애물 끝의 상대거리 a1≤0 또는 시작 a0>9m는 제외한다. 시작 거리 오름차순으로 정렬하고 이웃 a0−직전 a1≤4m인 첫 그룹만 묶는다. 각 장애물마다 좌(+1), 우(−1) 순으로 곱집합을 열거한다. 장애물과 벽 사이 자유폭이 2·c_min 미만인 쪽은 제외하고 나머지는 c=min(c_pref,free/2)만큼 여유를 둔다. 동점은 먼저 열거한 조합이다.

각 전이의 ka=max(a0−0.3,직전 s+0.2), kb=a1+0.3, ds=max(ka−전이 시작,0.2), k_shift=π²|Δd|/(2ds²)다. 장애물 위치 유효곡률 k/(1−k·d)의 절댓값이 1.1을 초과하거나 분모가 0.1 미만이면 제외한다. 비용은 |Δd| + w_clear·max(c_pref−c,0) + 2·[max(v²·k_shift/shift_ay−1,0)+max(k_shift/kappa_max−1,0)+max((|k_eff|+k_shift)/kappa_hard−1,0)]에 clip 위반 벌점 6·viol을 더한다. v는 최소 1로 계산한다. clearance ON이면 전체 경로 벽과 장애물 최소 여유 mc에 cl_w·max(cl_thr−mc,0)을 추가하며 실험 cl_w=1000이다.

메모리는 중심 s,d 차이가 각각 0.6m 미만인 장애물에 연결하고 차량보다 1m 이상 뒤인 기억은 제거한다. 기억을 강제한 최적을 먼저 찾고 불가능하면 자유 탐색한다. switch ON이고 기억된 상자가 switch_lock=3m 안이 아니면 자유 탐색하며 자유 비용+switch_margin=2가 기억 비용보다 엄격히 작을 때만 전환한다. 최종 목표점 뒤 release 거리에서 중앙으로 복귀하고 knot 사이 d는 코사인 보간한다. clip의 정확한 규칙은 아래와 같다.

### 그룹 clip 상세

벽은 해당 상자 구간의 5개 균등 표본에서 좌우 최소 폭을 사용한다. clip이 0이면 목표 및 전이를 조정하지 않는다. 1 이상이면 ka부터 kb까지 7개 균등 표본의 한계 `lo=-right+half_width+clip_margin`, `hi=left-half_width-clip_margin`으로 목표를 좌측은 최소 hi 이하, 우측은 최대 lo 이상으로 자른다. 자른 후 장애물 여유 부족 short가 1e-9보다 크면 clip=1은 조합을 거부하고 clip≥2는 short를 viol에 더한다.

전이 시작은 prev_s부터 ka−0.05까지 0.25m 간격으로 순서대로 시험해 최초 적합점을 고른다. clip≥2는 `ds_min=sqrt(pi²*abs(dd)*v²/(2*shift_ay))`, 최대 시작점을 `min(ka−0.05, ka−max(ds_min,0.3))`으로 더 제한한다. 각 시험은 prev_s부터 ka까지 0.1m 표본으로 코사인 전이를 평가하며 시작 전은 검사하지 않고 한계 ±1e-9를 허용한다. 적합점이 없으면 clip=1은 거부한다. clip≥2는 같은 시작점 격자에서 최대 벽 초과량이 최소인 점을 선택한다. 1e-9보다 뚜렷하게 작을 때만 갱신하므로 동점은 먼저 선택한 점이며 초과량을 viol에 더한다. 최종 knot는 직전 knot보다 최소 0.05m 앞으로 밀고, clearance는 시작부터 마지막 kb 미만까지 0.1m 표본의 벽 여유와 선택 측 원래 c의 최솟값을 사용한다. `grp_clip` 실험 기본은 0이다.
