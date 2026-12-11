#pragma once

namespace mppi_racer {

struct MPPIParams {
    int horizon = 30;
    double dt = 0.05;
    int samples = 1024;
    double lam = 1.0;
    double sigma_steer = 0.12;
    double sigma_accel = 2.5;
    int noise_knots = 6;
    double exploration_fraction = 0.0;
    double wheelbase = 0.33;
    double steer_max = 0.4189;
    double steer_rate_max = 3.2;
    int model_st_substeps = 0;
    // st_init_obs 1: the ST rollout starts from the yaw rate and slip angle carried tick to tick with the same ST
    // equations (steer estimate, current speed) instead of the kinematic values for the current steer.
    int st_init_obs = 0;
    // st_cmd_brake >0: the ST rollout drives its first st_cmd_steps steps with the acceleration the simulator's speed
    // controller gives for the speed command sent (the candidate's speed st_cmd_look steps ahead): the speed change over
    // those steps times this braking gain (sim pid: 10*a_max/|v_min|), or st_cmd_acc when it speeds up (0: the candidate's
    // own acceleration). Costs see that rollout; the returned trajectory (speed command) keeps the candidate's speeds.
    double st_cmd_brake = 0.0;
    double st_cmd_acc = 0.0;
    int st_cmd_look = 6;
    int st_cmd_steps = 0;
    // st_imu 1: st_init_obs starts from the IMU yaw rate (mean since the last step, if fresh) and integrates the slip angle
    // with the measured acceleration; st_imu_acc_steps: the first rollout steps drive with the measured acceleration.
    int st_imu = 0;
    int st_imu_acc_steps = 0;
    double yaw_understeer = 0.0;
    double v_max = 10.0;
    double a_max = 8.0;
    double half_width = 0.155;
    double half_length = 0.29;
    int footprint = 0;
    double fp_front = 0.435;
    double fp_rear = 0.105;
    double fp_half_width = 0.1016;
    double fp_margin = 0.03;
    double w_d = 10.0;
    double w_heading = 2.0;
    double w_speed = 1.0;
    double w_speed_under = -1.0;
    double vref_gain = 1.0;
    double a_lat_max = 6.0;
    double w_alat = 5.0;
    double w_alat_car = 20.0;
    double w_bounds = 500.0;
    double wall_hit_w = 0.0;
    int plan_vref = 0;        // 1이면 그룹 계획의 허용 속도(speed_allow, 쉴드 속도 이상)로 MPPI 기준 속도를 자른다, 2면 차가 그보다 빠를 때만
    double wall_lag_tau = 0.; // >0: 벽 쪽으로 향하는 차는 v*sin(방향각)*이 시간만큼 그 벽에 더 가까운 것으로 본다(조향 지연)
    int wall_lag_hit = 0;     // 1: wall_lag_tau 이동량을 여유 비용이 아니라 벽 충돌 판정에 쓴다
    int wall_corner = 0;      // 1이면 벽 비용을 차 앞 모서리가 있는 위치의 벽으로도 잰다(중심 기준과 큰 쪽)
    double bounds_margin = 0.10;
    double obs_margin_s = 0.40;
    double obs_margin_d = 0.25;
    double w_collision = 1000.0;
    double w_near = 30.0;
    double obs_inflate = 0.0;
    double ttc_threshold = 1.5;
    double w_ttc = 20.0;
    double w_terminal = 0.0;
    double pp_fraction = 0.0;
    double pp_ld_min = 0.8;
    double pp_ld_gain = 0.25;
    double offset_fraction = 0.0;
    double offset_max = 1.0;
    int offset_n = 6;
    int offset_only_obstacles = 1;
    int speed_profile_mode = 0;
    double profile_a_lat = 6.0;
    double profile_a_dec = 4.0;
    double profile_dist = 12.0;
    double profile_brake_thr = 1.0;
    double profile_a_acc = 4.0;
    double side_pref_w = 0.0;
    double side_pref_window = 6.0;
    double side_pref_extra = 0.15;
    int side_pref_clip = 0;
    int side_keep = 0;
    double side_keep_ttl = 1.5;
    double side_hyst = 0.3;
    int grp_plan = 0;
    double grp_extent_only = 0.0;  // >0: grp_extent_mem widens only boxes narrower in d than this
    int grp_extent_mem = 0;  // >0: planner and MPPI costs see merge_extents(obstacles, memory, this many calls, 0.45)
    double under_slope = 0.0;  // >0: no w_speed_under on a step whose group plan has |dd/ds| above this within under_look m
    double under_look = 3.0;   // under_slope: how far ahead (m) a plan segment may start to count
    double grp_sliver_mppi = 0.0;  // >0: the MPPI costs see grow_slivers(obstacles, group plan, this width)
    double grp_range = 9.0;
    double grp_gap = 4.0;
    double grp_c_pref = 0.25;
    double grp_c_min = 0.10;
    double grp_kappa_max = 1.1;
    double grp_shift_ay = 6.0;
    double grp_release = 3.0;
    int grp_clip = 0;
    double grp_clip_margin = 0.10;
    int grp_switch = 0;
    double grp_switch_margin = 2.0;
    int grp_clearance = 0;
    double grp_cl_thr = 0.15;
    double grp_cl_w = 1000.0;
    double grp_switch_lock = 0.0;
    int obs_fallback = 0;
    double obs_yaw_understeer = 0.05;
    double obs_sigma_steer = 0.12;
    double obs_sigma_accel = 2.5;
    double w_dsteer_curv = 0.0;
    double sigma_curv_gain = 0.0;
    double w_dsteer = 20.0;
    double w_daccel = 0.05;
    double ttc_floor = 0.5;
    double shield_speed = 0.0;
    int speed_step = 1;
    int margin_squeeze = 0;
    double squeeze_floor_d = 0.10;
    double squeeze_slack = 0.04;
    double gap_close = 0.0;   // >0이면 장애물과 벽 사이가 차폭+이 값보다 좁을 때 그 쪽을 막힌 것으로 계산한다. 0=기존 동작
};

}  // namespace mppi_racer
