#pragma once
#include "mppi_racer/runtime.hpp"
#include "group_planner.hpp"
#include "raw_confirm.hpp"
#include "stuck_release.hpp"
#include <memory>
namespace mppi_racer::b {
struct NodeConfig {
 double control_rate=40,k_accel=4.755,k_brake=19.02,state_timeout=.5,
 delay_comp_s=0,steer_lpf_alpha=1,speed_lookahead_vmin=0,start_cap_s=0,start_speed_cap=3,
 unstick_s=0,unstick_hold_s=2,unstick_speed=1,shield_stop_dist=0,
 raw_min_size=.08,cd_a_dec=2.5,cd_margin=.8,cd_vmin=1.5,cd_lat=.8,vis_cap_scale=1;
 int speed_lookahead_steps=0,seed=0,raw_confirm_frames=3,shield_fix=0;
 bool raw_obstacles=false,cond_decel=false,shield_stuck_escape=false;
 int grp_merge=0,grp_ramp_k=0;
 double grp_pair_w=0.0;
 EscapeConfig escape;
 Array vis_s,vis_v;
};
struct ControlTrace {
 Profile profile;bool capture_stages=false;std::map<std::string,double> stages;
 State state{};double s=0,d=0,accel=0,min_ttc=0;bool shield=false;std::size_t n_obs=0;
 std::int64_t step_begin_ns=0,step_end_ns=0,post_end_ns=0;
 const char* status="not_ready";
};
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
 bool fault_=false,geometry_fault_=false;
 std::optional<double> odom_time_,tracked_time_,published_speed_,published_time_;
 void refresh();
 Drive emit(double,double,double,bool=false);
public:
 ControlCore(MPPIParams={},NodeConfig={});
 bool waypoints(Array x,Array y,Array vx,Array left,Array right);
 void pose(double x,double y,double yaw,double time);
 void odometry(double speed,std::optional<double> now={}){velocity_=speed;odom_time_=now;}
 void tracked(std::vector<Obstacle> obs,std::optional<double> now={});
 // Internal acceptance API only: no operational ROS reset service.
 bool reset_explicit(double now);
 void raw(double now,const std::vector<std::array<double,4>>&);
 std::optional<Drive> control(double now,ControlTrace* trace=nullptr);
 void published(double steer,double speed,double now) {published_speed_=speed;published_time_=now;steering_.command(steer,now);if(release_)release_->observe(speed);}
 bool faulted()const{return fault_;}
 std::size_t generation()const{return generation_;}
 const TrackGeometry* geometry()const{return track_.get();}
 const PlannerRuntime* planner()const{return planner_.get();}
 const GroupPlanner* group()const{return group_.get();}
 const RawConfirmer* raw_confirmer()const{return raw_.get();}
 double observer(double now){return steering_.estimate(now);}
};
}
