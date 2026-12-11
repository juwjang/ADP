#pragma once
#include "mppi_racer/runtime.hpp"
#include "group_planner.hpp"
#include "raw_confirm.hpp"
#include "stuck_release.hpp"
#include "arc_escape.hpp"
#include <memory>
#include <limits>
#include <utility>
namespace mppi_racer::b {
struct NodeConfig {
 double control_rate=40,k_accel=4.755,k_brake=19.02,state_timeout=.5,
 delay_comp_s=0,steer_lpf_alpha=1,speed_lookahead_vmin=0,start_cap_s=0,start_speed_cap=3,
 unstick_s=0,unstick_hold_s=2,unstick_speed=1,shield_stop_dist=0,
 // arc_escape_s >0: tracked obstacles and below 0.1 m/s this long -> look for two arcs from the pose past the boxes ahead
 // (real body, arc_escape_margin, see arc_escape.hpp) and drive the roomiest at arc_escape_v, looked for again every tick;
 // stand when there is none. Back to the MPPI past the goal, with nothing ahead, or after arc_escape_max s.
 arc_escape_s=0,arc_escape_v=1,arc_escape_max=4,arc_escape_margin=.03,
 // fx105 (all 0: as above): arc_escape_sv rad/s the wheels turn at, in the search; arc_escape_cap: above margin+cap
 // keep the turn already driven; arc_escape_guard s: while 0.1 <= v < arc_escape_guard_v, if this command for that
 // long leaves no way past the box ahead, start the escape now (forced_stop 6).
 arc_escape_sv=0,arc_escape_cap=0,arc_escape_guard=0,arc_escape_guard_v=1,
 // fx106 (0: as above): arc_escape_mem s: the escape sees each box as the union of what it saw of it in the last mem s
 // (a box seen edge-on shrinks to a sliver).
 arc_escape_mem=0,
 // st16 (0: as above): obs_keep s: a tracked box that shrinks below 0.6 of the largest width or length seen of it (a box
 // seen up close turns into a sliver) is replaced by its last whole view; boxes not seen for obs_keep s are forgotten.
 obs_keep=0,
 // st30 (0: as above): pose_lead_s s: the pose is this old when it arrives. The MPPI starts from the pose carried from
 // (arrival - pose_lead_s) to now along an arc: the current speed and the yaw rate between two poses >= 0.035 s apart.
 pose_lead_s=0,
 // fx107 (0: as above): arc_escape_link m: the escape ends behind the first group of boxes ahead (boxes within link m)
 arc_escape_link=0,
 // st7 (0: as above): brake_mu m/s^2: a brake in a turn keeps brake + lateral acceleration within brake_mu (a friction
 // circle; at least 2 m/s^2 of brake): the speed command drops at most that brake / brake_k below the speed (the
 // simulator brakes about brake_k times the speed error). Lateral acceleration: v^2 tan|steer| / wheelbase.
 brake_mu=0,brake_k=10,
 raw_min_size=.08,cd_a_dec=2.5,cd_margin=.8,cd_vmin=1.5,cd_lat=.8,vis_cap_scale=1;
 double vis_cap_a_lat=6.0,vis_cap_swerve=0.7,vis_cap_a_dec=6.0,vis_cap_vmin=1.0,vis_cap_max_dist=15.0;
 int vis_cap_auto=0,vis_cap_k_step=5;
 int speed_lookahead_steps=0,seed=0,raw_confirm_frames=3,shield_fix=0;
 // start_wait_s >0: hold at the start until perception messages arrive (raw_confirm_frames raw frames, or one tracked message), at most this long.
 double start_wait_s=0;
 // shield_prop 1: when the shield trips, slow down only to the speed that restores the ttc_floor margin (never below shield_speed).
 int shield_prop=0;
 int arc_escape_guard_cmd=0;   // st9: 1 = the guard only while this speed command is also below arc_escape_guard_v (creeping, not starting)
 int arc_escape_lost=0;   // fx106: 1 = lost the way while escaping -> back to the MPPI (forced_stop 7), not stand
 // plan_speed 1: keep the speed command at or below what the group plan can be driven at, and on a roomy plan
 // let the shield command that speed instead of shield_speed (never below shield_speed).
 int plan_speed=0;
 // shield_hold 1: while the shield is on, command up to shield_speed when the plan wants to go on (instead of following a slowing car down).
 int shield_hold=0;
 // shield_tight_floor >0: unless the group plan is roomy, trip the shield below this TTC and brake to shield_speed
 // (the original shield), whatever the MPPI ttc_floor is. shield_prop then applies to roomy passes only.
 double shield_tight_floor=0;
 bool raw_obstacles=false,cond_decel=false,shield_stuck_escape=false,diagnostics=false;
 int grp_merge=0,grp_ramp_k=0;
 int grp_real=0; double grp_hw_real=.1016, grp_err_shift=.62, grp_err_speed=0, grp_err_cap=0;
 int grp_diag=0, grp_alt_diag=0, grp_cl_release=0; double grp_os=0.0; double grp_pair_w=0.0, grp_lock_override=std::numeric_limits<double>::infinity(); double grp_new_margin=0, grp_new_front=0, grp_new_move=0, grp_switch_prog=0, grp_lock_break=0; int grp_commit=0, grp_merge_cap=0, grp_kappa_soft=0; double grp_tight_thr=0; double grp_roomy_margin=0; int grp_commit_fit=0; int grp_switch_hold=0; int grp_tight_body=0; int grp_cl_each=0; int grp_keep_line=0; int grp_tight_all=0; double grp_sliver_w=0; int grp_settle=0; double grp_forget=0; int grp_lock_roomier=0;int grp_switch_reach=0; int grp_keep_release=0; int grp_exit_reach=0; int grp_no_zigzag=0; int grp_reach_geo=0;double grp_geo_grade=0.0;int grp_between_fit=0;int grp_merge_stage=0;int grp_sliver_geo=0;double grp_reach_grade=0.0; int grp_between=0; int grp_exit_hold=0;
 // fast_prof 1: run the MPPI speed reference on a curvature rule profile instead of the waypoint speeds:
 // min(fast_v_top, sqrt(fast_a_lat/|kappa|)) per resampled point, then fast_a_acc forward / fast_a_dec backward around the loop.
 // fast_revert 1: while obstacles are tracked, and fast_revert_hold s after the last one, use the waypoint speeds again
 // (the avoidance was tuned on them); the rule profile comes back once the track is clear.
 int fast_prof=0,fast_revert=0;
 // fast_revert_cut 1 (with fast_prof and fast_revert): the revert only swaps the MPPI speed reference, so the command
 // comes down slowly. From the moment the revert switches on, hold the speed command at the waypoint speed of the
 // car position until the car has come down to it, once per revert; after that the command is the usual one.
 int fast_revert_cut=0;
 // fast_revert_sel 1 (with fast_prof and fast_revert): only an obstacle near the band the car is going to drive
 // switches the revert on: from the line (d 0) to the car, widened to the knots of the last group plan; near = a lateral
 // gap below obs_margin_d after the half width, where the MPPI obstacle cost starts. An obstacle behind the car does not count.
 int fast_revert_sel=0;
 int fast_revert_tight=0;   // 1: no revert spans while the group plan is roomy (all targets at c_pref or more)
 // fast_revert_win >0 (with fast_prof and fast_revert): instead of swapping the whole reference to the waypoint
 // speeds, cap the rule profile at the waypoint speed only from fast_revert_win metres before each counted obstacle
 // to half_length past it (the braking into it follows fast_a_dec). Counted = not behind the car and, with
 // fast_revert_sel, near the band; held fast_revert_hold s like the revert. 0 keeps the whole-profile revert.
 double fast_revert_win=0;
 double fast_a_lat=7.0,fast_a_acc=5.0,fast_a_dec=7.0,fast_v_top=7.4,fast_revert_hold=0.3;
 // fast_sight_min >0 (with fast_prof): where the track sight distance (sight_distance: 15 m horizon, 0.5 m steps) is
 // below this many metres, cap the rule profile at the waypoint speed, so a blind corner is driven as before even
 // with no obstacle seen yet; the braking into it follows fast_a_dec. 0 keeps the plain rule profile.
 double fast_sight_min=0;
 EscapeConfig escape;
 Array vis_s,vis_v;
};
struct Diagnostics {
 double x=std::numeric_limits<double>::quiet_NaN(),y=x,yaw=x,v=x,accel=x,min_ttc=x,mppi_speed=x,plan_v0=x,plan_vmin=x,vis_cap=x,px5=x,py5=x,px10=x,py10=x,px0=x,py0=x;
 int shield=-1,forced_stop=-1;
};
struct VisibilityStats { std::size_t count=0; double min_cap=0,min_s=0,below_vmax_ratio=0; };
struct Drive {double steer=0,speed=0;bool stop=false;};
// grp_settle: the car is settled for a tight gap when it is within half the gap clearance of the gap target and, driving
// straight on with its heading error to the track, still within it when it reaches the gap (distance ahead; <=0: beside it).
bool settled_for(double d,double heading_error,double ahead,double target,double clearance);
class ControlCore {
 friend struct ControlCoreTestAccess;
 MPPIParams p_;NodeConfig c_;
 // Reverse destruction: planner before group before geometry.
 std::unique_ptr<TrackGeometry> track_;
 std::unique_ptr<GroupPlanner> group_;
 std::unique_ptr<PlannerRuntime> planner_;
 std::unique_ptr<RawConfirmer> raw_;
 std::unique_ptr<ShieldStuckRelease> release_;
 SteeringObserver steering_;
 Array x_,y_,left_,right_,vx_;
 std::vector<Obstacle> published_,obstacles_;
 std::optional<State> pose_;std::optional<double> velocity_,pose_time_,last_step_,first_,moved_,until_,wait_from_,esc_from_,esc_goal_,esc_start_,esc_k1_,obs_seen_;ArcEscapeMemory esc_mem_;struct ObsKeep{Obstacle box;double maxw,maxl,t;};std::vector<ObsKeep> obs_keep_;std::vector<std::pair<double,double>> yaw_hist_;
 bool started_=false;int perception_frames_=0;
 std::vector<bool> fast_short_;   // fast_sight_min: resampled points whose sight is short (empty when off)
 bool settle_hold_=false;   // grp_settle: the shield slowed the car for a tight gap and the car has not settled into it yet
 bool fast_cut_=false;   // fast_revert_cut: the car has not yet come down to the waypoint speed in this revert
 std::vector<std::pair<double,double>> fast_spans_,fast_applied_;bool fast_dirty_=false;   // fast_revert_win: capped spans (wanted, in use)
 bool fast_reverted_=false;std::optional<double> fast_seen_;   // fast_revert: waypoint speeds in use; last time an obstacle was tracked
 double since_shift_=0,last_accel_=0,last_steer_=0;
 std::size_t generation_=0,raw_generation_=0;
 bool fault_=false;
 Diagnostics diag_;
 std::optional<VisibilityStats> visibility_stats_;
 void refresh();
 Drive emit(double,double,double,bool=false);
public:
 ControlCore(MPPIParams={},NodeConfig={});
 bool waypoints(Array x,Array y,Array vx,Array left,Array right);
 void pose(double x,double y,double yaw,double time);
 // ControlCore::odometry 함수는 주성호 담당
 void odometry(double speed){velocity_=speed;}
 // ControlCore::imu 함수는 장주원 담당
 void imu(double yaw_rate,double accel){if(planner_)planner_->imu(yaw_rate,accel);}   // see st_imu
 void tracked(std::vector<Obstacle> obs);
 void raw(double now,const std::vector<std::array<double,4>>&);
 std::optional<Drive> control(double now);
 // ControlCore::published 함수는 주성호 담당
 void published(double steer,double speed,double now) {steering_.command(steer,now);if(release_)release_->observe(speed);}
 const std::optional<VisibilityStats>& visibility_stats() const { return visibility_stats_; }
 const Diagnostics& diagnostics() const { return diag_; }
 const std::vector<Obstacle>& diagnostic_obstacles() const { return obstacles_; }
 const ShieldStuckRelease* diagnostic_release() const { return release_.get(); }
 std::optional<std::pair<double,double>> diagnostic_frenet() const;
 // ControlCore::faulted 함수는 주성호 담당
 bool faulted()const{return fault_;}
 // ControlCore::generation 함수는 주성호 담당
 std::size_t generation()const{return generation_;}
 // ControlCore::geometry 함수는 주성호 담당
 const TrackGeometry* geometry()const{return track_.get();}
 // ControlCore::planner 함수는 주성호 담당
 const PlannerRuntime* planner()const{return planner_.get();}
 // ControlCore::group 함수는 주성호 담당
 const GroupPlanner* group()const{return group_.get();}
 // ControlCore::raw_confirmer 함수는 주성호 담당
 const RawConfirmer* raw_confirmer()const{return raw_.get();}
 // ControlCore::observer 함수는 주성호 담당
 double observer(double now){return steering_.estimate(now);}
};
}
