#include "control_core.hpp"
#include "group_evaluator.hpp"
#include "escape_track.hpp"
#include "cond_decel.hpp"
#include <algorithm>
#include <chrono>
#include <type_traits>
#include <cmath>
#include <stdexcept>
namespace mppi_racer::b {
namespace {
bool close(const Array& a,const Array& b) {
 if(a.size()!=b.size())return false;
 for(std::size_t i=0;i<a.size();++i)if(!(std::abs(a[i]-b[i])<=1e-8+1e-5*std::abs(b[i])))return false;
 return true;
}
Options options(const MPPIParams& p,const NodeConfig& c) {
 Options o;o.half_width=p.half_width;o.range=p.grp_range;o.gap=p.grp_gap;o.c_pref=p.grp_c_pref;o.c_min=p.grp_c_min;
 o.kappa_max=p.grp_kappa_max;o.shift_ay=p.grp_shift_ay;o.release=p.grp_release;o.clip=p.grp_clip;
 o.clip_margin=p.grp_clip_margin;o.switching=p.grp_switch;o.switch_margin=p.grp_switch_margin;
 o.switch_lock=p.grp_switch_lock;o.clearance=p.grp_clearance;o.cl_thr=p.grp_cl_thr;o.cl_w=p.grp_cl_w;
 o.merge=c.grp_merge;o.ramp_k=c.grp_ramp_k;o.pair_w=c.grp_pair_w;return o;
}
}
ControlCore::ControlCore(MPPIParams p,NodeConfig c):p_(p),c_(c),steering_(p.steer_rate_max) {
 if(!(std::isfinite(c.control_rate)&&c.control_rate>0&&p.dt>0&&p.horizon>0&&p.samples>0&&c.k_accel>0&&c.k_brake>0&&
 c.state_timeout>0&&c.steer_lpf_alpha>=0&&c.steer_lpf_alpha<=1))throw std::invalid_argument("invalid control parameters");
 for(double value:{p.dt,p.v_max,p.a_max,p.steer_max,p.wheelbase,c.k_accel,c.k_brake,c.state_timeout,c.delay_comp_s,c.grp_pair_w})
 if(!std::isfinite(value))throw std::invalid_argument("nonfinite control configuration");
 const auto speed_index=p.speed_step<0?static_cast<long long>(p.horizon)+1+p.speed_step:static_cast<long long>(p.speed_step);
 if(speed_index<0 || speed_index>p.horizon || p.v_max<0 || p.a_max<=0 || p.steer_max<=0 || p.wheelbase<=0 || c.delay_comp_s<0)
 throw std::invalid_argument("invalid control range");
 // Reject unrepresentable shared-array sizes before the planner allocates anything.
 const auto k=static_cast<std::size_t>(p.samples),t=static_cast<std::size_t>(p.horizon);
 const auto max_elements=Array{}.max_size();
 auto fits=[&](std::initializer_list<std::size_t> shape){
  std::size_t count=1;
  for(auto n:shape){if(n && count>max_elements/n)throw std::invalid_argument("unrepresentable planner array");count*=n;}
 };
 fits({k,t,2});fits({k,t+1,4});
 for(double value:c.vis_s)if(!std::isfinite(value))throw std::invalid_argument("nonfinite visibility location");
 for(double value:c.vis_v)if(!std::isfinite(value))throw std::invalid_argument("nonfinite visibility speed");
 if(c.shield_stuck_escape) {
 if(c.shield_fix!=0)throw std::invalid_argument("shield_stuck_escape requires shield_fix=0");
 release_=std::make_unique<ShieldStuckRelease>(c.escape,p.half_width,p.half_length,p.bounds_margin,p.wheelbase,p.shield_speed,p.ttc_floor);
 }
 if(c.vis_s.size()!=c.vis_v.size())throw std::invalid_argument("visibility dimensions");
}
bool ControlCore::waypoints(Array x,Array y,Array v,Array l,Array r) {
 if(x.size()<4 || y.size()!=x.size() || v.size()!=x.size() || l.size()!=x.size() || r.size()!=x.size())return false;
 for(auto a:{x,y,v,l,r})for(double z:a)if(!std::isfinite(z))return false;
 if(std::hypot(x.front()-x.back(),y.front()-y.back())<1e-3) {
 x.pop_back();y.pop_back();v.pop_back();l.pop_back();r.pop_back();
 }
 try {
 if(track_) {
 // Exact geometry equality is deliberate: only velocity changes are supported.
 if(x!=x_ || y!=y_ || l!=left_ || r!=right_) {geometry_fault_=true;fault_=true;return false;}
 if(close(v,vx_))return true;
 auto prepared=track_->prepare_speed_profile(v);planner_->apply_speed_profile(std::move(prepared));
 vx_=std::move(v);++generation_;return true;
 }
 auto track=std::make_unique<TrackGeometry>(x,y,v,l,r);
 auto group=std::make_unique<GroupPlanner>(track->data(),options(p_,c_));
 auto planner=make_planner(*track,p_,std::uint64_t(c_.seed));
 planner->bind_group_planner(*group,evaluate);
 x_=std::move(x);y_=std::move(y);left_=std::move(l);right_=std::move(r);vx_=std::move(v);
 track_=std::move(track);group_=std::move(group);planner_=std::move(planner);++generation_;return true;
 }catch(const std::exception&){return false;}
}
bool ControlCore::reset_explicit(double now) {
 auto fresh=[&](std::optional<double> t){return t && std::isfinite(*t) && now>=*t && now-*t<=c_.state_timeout;};
 if(!fault_ || geometry_fault_ || !std::isfinite(now) || !track_ || !pose_ || !velocity_ ||
 !fresh(pose_time_) || !fresh(odom_time_) || !fresh(tracked_time_) ||
 !fresh(published_time_) || !published_speed_ || *published_speed_!=0. || !std::isfinite(*velocity_) || std::abs(*velocity_)>.1 ||
 !std::isfinite(pose_->x)||!std::isfinite(pose_->y)||!std::isfinite(pose_->yaw))return false;
 // A tracked heartbeat cannot certify raw sensor freshness. That contract is pending.
 if(c_.raw_obstacles)return false;
 for(const auto& o:published_)for(double v:{o.s_start,o.s_end,o.d_lo,o.d_hi,o.vs,o.vd})if(!std::isfinite(v))return false;
 try {
 ControlCore next(p_,c_);
 if(!next.waypoints(x_,y_,vx_,left_,right_))return false;
 next.pose_=pose_;next.pose_time_=pose_time_;next.velocity_=velocity_;next.odom_time_=odom_time_;
 next.tracked(published_,tracked_time_);next.generation_=generation_+1;
 next.published(0.,0.,now);
 // All allocations/factory/bind operations succeeded before replacing the old state.
 static_assert(std::is_nothrow_move_assignable<ControlCore>::value,"reset commit must not throw");
 planner_.reset();group_.reset();raw_.reset();release_.reset();track_.reset();
 *this=std::move(next);return true;
 }catch(const std::exception&){return false;}
}
void ControlCore::pose(double x,double y,double yaw,double time){pose_=State{x,y,yaw,0};pose_time_=time;}
void ControlCore::refresh(){obstacles_=c_.raw_obstacles&&raw_?merge_obstacles(published_,raw_->confirmed(),track_->data()):published_;}
void ControlCore::tracked(std::vector<Obstacle> obs,std::optional<double> now){tracked_time_=now;
 for(const auto& o:obs)for(double value:{o.s_start,o.s_end,o.d_lo,o.d_hi,o.vs,o.vd})
  if(!std::isfinite(value)){tracked_time_.reset();fault_=true;return;}
 published_=std::move(obs);refresh();}
void ControlCore::raw(double now,const std::vector<std::array<double,4>>& det) {
 if(!c_.raw_obstacles || !track_)return;
 if(!raw_ || raw_generation_!=generation_) {
 RawConfig config;config.confirm_frames=c_.raw_confirm_frames;config.min_size=c_.raw_min_size;
 raw_=std::make_unique<RawConfirmer>(track_->data(),config);raw_generation_=generation_;
 }
 auto idx=planner_->current_idx();
 raw_->update(now,det,idx?std::optional<double>(*idx*track_->data().spacing):std::nullopt);refresh();
}
Drive ControlCore::emit(double steer,double speed,double now,bool stop) {
 steering_.command(steer,now);if(release_)release_->observe(speed);return {steer,speed,stop};
}
std::optional<Drive> ControlCore::control(double now,ControlTrace* trace) {
 auto stamp=[](){return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();};
 if(trace){bool capture=trace->capture_stages;*trace=ControlTrace{};trace->capture_stages=capture;}
 auto stage=[&](const char* key,double value){if(trace && trace->capture_stages)trace->stages[key]=value;};
 if(trace && fault_)trace->status="fault";
 if(fault_)return emit(0,0,now,true);
 if(!planner_ || !pose_ || !velocity_)return {};
 if(odom_time_ && now-*odom_time_>c_.state_timeout){if(trace)trace->status="stale_odom";return emit(0,0,now,true);}
 if(now-*pose_time_>c_.state_timeout){if(trace)trace->status="stale_pose";return emit(0,0,now,true);}
 try {
 State state=*pose_;state.v=std::max(*velocity_,0.);
 if(!std::isfinite(now)||!std::isfinite(*pose_time_)||!std::isfinite(state.x)||!std::isfinite(state.y)||!std::isfinite(state.yaw)||!std::isfinite(*velocity_))throw std::runtime_error("nonfinite state");
 if(last_step_)since_shift_+=now-*last_step_;
 last_step_=now;bool shift=since_shift_>=p_.dt;
 if(shift)since_shift_=std::min(since_shift_-p_.dt,p_.dt);
 double steer_now=steering_.estimate(now);State plan_state=state;
 if(c_.delay_comp_s>0) {
 auto prediction=predict_state(state,steer_now,steering_.target_angle(),last_accel_,c_.delay_comp_s,p_.wheelbase,p_.v_max,p_.steer_max,p_.steer_rate_max);
 plan_state=prediction.first;steer_now=prediction.second;
 }
 if(trace)trace->step_begin_ns=stamp();
 auto result=planner_->step(plan_state,obstacles_,shift,steer_now,trace?&trace->profile:nullptr);
 if(trace){trace->step_end_ns=stamp();trace->status=result.shield?"shield":"normal";}
 if(!std::isfinite(result.steer)||!std::isfinite(result.accel)||!std::isfinite(result.speed))throw std::runtime_error("nonfinite planner command");
 double steer=std::clamp(lowpass(last_steer_,result.steer,c_.steer_lpf_alpha),-p_.steer_max,p_.steer_max);
 stage("steer_lpf",steer);last_steer_=steer;last_accel_=result.accel;
 auto project=[&](){int hint=planner_->current_idx().value_or(track_->locate(state.x,state.y));return track_->project(state.x,state.y,hint);};
 double speed;
 if(result.shield) {
 if(result.traj.size()<2)throw std::runtime_error("short trajectory");
 int n=std::min(std::max(c_.speed_lookahead_steps,1),int(result.traj.size())-1);
 speed=costs::shield_command(state.v,std::max(result.traj[n][3],0.),p_.shield_speed,c_.shield_fix);
 bool forced=false;auto pr=project();
 if(c_.shield_stop_dist>0)for(auto o:obstacles_) {
 double ahead=track_->s_diff(o.s_start,pr.s)-p_.half_length;
 if(pr.d+p_.half_width>o.d_lo && pr.d-p_.half_width<o.d_hi && 0<ahead && ahead<c_.shield_stop_dist){speed=0;forced=true;break;}
 }
 if(release_){auto creep=release_->consider(now,state,pr.s,pr.d,steer,true,result.accel,result.min_ttc,obstacles_,track_->data(),projector(*track_),forced);if(creep){speed=std::max(speed,*creep);if(trace)trace->status="escape";}}
 }else {
 if(release_)release_->reset();
 speed=speed_command(state.v,result.accel,c_.k_accel,c_.k_brake,p_.v_max);
 if(c_.speed_lookahead_steps>0) {
 if(result.traj.empty())throw std::runtime_error("empty trajectory");
 int n=std::min(c_.speed_lookahead_steps,int(result.traj.size())-1);double commanded=speed;
 speed=std::min(std::max(result.traj[n][3],0.),p_.v_max);
 if(state.v<c_.speed_lookahead_vmin)speed=std::max(speed,commanded);
 }
 if(p_.speed_profile_mode>0) {
 auto idx=planner_->current_idx();if(!idx)throw std::runtime_error("missing projection");
 double prof=std::min(planner_->speed_profile(*idx),p_.v_max);
 prof=std::clamp(prof,state.v-1.25*p_.profile_a_dec/c_.k_brake,state.v+p_.profile_a_acc/c_.k_accel);
 if(!obstacles_.empty() || (p_.speed_profile_mode==2&&result.accel<-p_.profile_brake_thr))speed=std::min(prof,speed);else speed=prof;
 }
 }
 stage("base_speed",speed);
 if(c_.cond_decel&&!obstacles_.empty()){auto pr=project();speed=std::min(speed,cond_decel_cap(track_->data(),pr.s,pr.d,obstacles_,p_.half_width,p_.half_length,c_.cd_a_dec,c_.cd_margin,c_.cd_vmin,c_.cd_lat));}
 stage("cond",speed);
 if(!c_.vis_s.empty()) {
 auto pr=project();std::vector<std::pair<double,double>> points;
 double length=track_->data().length;
 for(std::size_t i=0;i<c_.vis_s.size();++i){double s=std::fmod(c_.vis_s[i],length);if(s<0)s+=length;points.push_back({s,c_.vis_v[i]});}
 std::stable_sort(points.begin(),points.end());
 auto first=points.front(),last=points.back();points.insert(points.begin(),{last.first-length,last.second});points.push_back({first.first+length,first.second});
 auto hi=std::upper_bound(points.begin(),points.end(),pr.s,[](double s,const auto& x){return s<x.first;});
 auto lo=hi-1;double v=lo->second+(hi->second-lo->second)*(pr.s-lo->first)/(hi->first-lo->first);
 speed=std::min(speed,v*c_.vis_cap_scale);
 }
 stage("visibility",speed);
 if(c_.unstick_s>0) {
 if(state.v>.1||!moved_)moved_=now;
 if(now-*moved_>c_.unstick_s&&!until_)until_=now+c_.unstick_hold_s;
 if(until_){if(now<*until_)speed=std::max(speed,c_.unstick_speed);else{until_.reset();moved_=now;}}
 }
 stage("unstick",speed);
 if(c_.start_cap_s>0){if(!first_)first_=now;if(now-*first_<c_.start_cap_s)speed=std::min(speed,c_.start_speed_cap);}
 stage("start_cap",speed);
 if(!std::isfinite(steer)||!std::isfinite(speed))throw std::runtime_error("nonfinite final command");
 if(trace){auto pr=project();trace->state=state;trace->s=pr.s;trace->d=pr.d;trace->accel=result.accel;trace->min_ttc=result.min_ttc;trace->shield=result.shield;trace->n_obs=obstacles_.size();trace->post_end_ns=stamp();}
 return emit(steer,speed,now);
 }catch(const std::exception&){if(trace){trace->status="fault";trace->post_end_ns=stamp();}fault_=true;return emit(0,0,now,true);}
}
}
