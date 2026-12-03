#pragma once
#include "mppi_racer/runtime.hpp"
#include "group_planner.hpp"
#include "raw_confirm.hpp"
#include "stuck_release.hpp"
#include <memory>
#include <limits>
#include <utility>
namespace mppi_racer::b {
struct NodeConfig {
 double control_rate=40,k_accel=4.755,k_brake=19.02,state_timeout=.5,
 delay_comp_s=0,steer_lpf_alpha=1,speed_lookahead_vmin=0,start_cap_s=0,start_speed_cap=3,
 unstick_s=0,unstick_hold_s=2,unstick_speed=1,shield_stop_dist=0,
 raw_min_size=.08,cd_a_dec=2.5,cd_margin=.8,cd_vmin=1.5,cd_lat=.8,vis_cap_scale=1;
 double vis_cap_a_lat=6.0,vis_cap_swerve=0.7,vis_cap_a_dec=6.0,vis_cap_vmin=1.0,vis_cap_max_dist=15.0;
 int vis_cap_auto=0,vis_cap_k_step=5;
 int speed_lookahead_steps=0,seed=0,raw_confirm_frames=3,shield_fix=0;
 bool raw_obstacles=false,cond_decel=false,shield_stuck_escape=false,diagnostics=false;
 int grp_merge=0,grp_ramp_k=0;
 int grp_real=0; double grp_hw_real=.1016, grp_err_shift=.62, grp_err_speed=0, grp_err_cap=0;
 int grp_diag=0, grp_alt_diag=0, grp_cl_release=0, grp_force_side=0; double grp_force_s0=0, grp_force_s1=0, grp_os=0.0; double grp_pair_w=0.0, grp_lock_override=std::numeric_limits<double>::infinity();
 EscapeConfig escape;
 Array vis_s,vis_v;
};
struct Diagnostics {
 double x=std::numeric_limits<double>::quiet_NaN(),y=x,yaw=x,v=x,accel=x,min_ttc=x,mppi_speed=x,plan_v0=x,plan_vmin=x,vis_cap=x;
 int shield=-1,forced_stop=-1;
};
struct VisibilityStats { std::size_t count=0; double min_cap=0,min_s=0,below_vmax_ratio=0; };
struct Drive {double steer=0,speed=0;bool stop=false;};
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
 std::optional<State> pose_;std::optional<double> velocity_,pose_time_,last_step_,first_,moved_,until_;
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
 void odometry(double speed){velocity_=speed;}
 void tracked(std::vector<Obstacle> obs);
 void raw(double now,const std::vector<std::array<double,4>>&);
 std::optional<Drive> control(double now);
 void published(double steer,double speed,double now) {steering_.command(steer,now);if(release_)release_->observe(speed);}
 const std::optional<VisibilityStats>& visibility_stats() const { return visibility_stats_; }
 const Diagnostics& diagnostics() const { return diag_; }
 const std::vector<Obstacle>& diagnostic_obstacles() const { return obstacles_; }
 const ShieldStuckRelease* diagnostic_release() const { return release_.get(); }
 std::optional<std::pair<double,double>> diagnostic_frenet() const;
 bool faulted()const{return fault_;}
 std::size_t generation()const{return generation_;}
 const TrackGeometry* geometry()const{return track_.get();}
 const PlannerRuntime* planner()const{return planner_.get();}
 const GroupPlanner* group()const{return group_.get();}
 const RawConfirmer* raw_confirmer()const{return raw_.get();}
 double observer(double now){return steering_.estimate(now);}
};
}
