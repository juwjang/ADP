#include "control_core.hpp"
#include "group_evaluator.hpp"
#include "escape_track.hpp"
#include "cond_decel.hpp"
#include <algorithm>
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
 Options o;o.half_width=p.footprint ? p.fp_half_width+p.fp_margin : p.half_width;o.range=p.grp_range;o.gap=p.grp_gap;o.c_pref=p.grp_c_pref;o.c_min=p.grp_c_min;
 o.kappa_max=p.grp_kappa_max;o.shift_ay=p.grp_shift_ay;o.release=p.grp_release;o.clip=p.grp_clip;
 o.clip_margin=p.grp_clip_margin;o.switching=p.grp_switch;o.switch_margin=p.grp_switch_margin;
 o.switch_lock=p.grp_switch_lock;o.clearance=p.grp_clearance;o.cl_thr=p.grp_cl_thr;o.cl_w=p.grp_cl_w;
 o.real=c.grp_real==1;o.hw_real=c.grp_hw_real;o.front=p.fp_front;o.rear=p.fp_rear;o.err_shift=c.grp_err_shift;o.err_speed=c.grp_err_speed;o.err_cap=c.grp_err_cap;o.diag=c.grp_diag==1;o.alt_diag=c.grp_alt_diag==1;o.merge=c.grp_merge;o.ramp_k=c.grp_ramp_k;o.pair_w=c.grp_pair_w;o.lock_override=c.grp_lock_override;o.cl_release=c.grp_cl_release;o.force_side=c.grp_force_side;o.force_s0=c.grp_force_s0;o.force_s1=c.grp_force_s1;o.os=c.grp_os;return o;
}
}
ControlCore::ControlCore(MPPIParams p,NodeConfig c):p_(p),c_(c),steering_(p.steer_rate_max) {
 if(!(std::isfinite(c.control_rate)&&c.control_rate>0&&p.dt>0&&p.horizon>0&&p.samples>0&&c.k_accel>0&&c.k_brake>0&&
 c.state_timeout>0&&c.steer_lpf_alpha>=0&&c.steer_lpf_alpha<=1))throw std::invalid_argument("invalid control parameters");
 if(c.grp_real!=0 && c.grp_real!=1)throw std::invalid_argument("grp_real must be 0 or 1");
 if(c.grp_real==1 && !(std::isfinite(p.fp_front)&&p.fp_front>=0 && std::isfinite(p.fp_rear)&&p.fp_rear>=0))throw std::invalid_argument("invalid footprint lengths");
 if(!(std::isfinite(c.grp_hw_real)&&c.grp_hw_real>0 && std::isfinite(c.grp_err_shift)&&c.grp_err_shift>=0 && std::isfinite(c.grp_err_speed)&&c.grp_err_speed>=0 && std::isfinite(c.grp_err_cap)&&c.grp_err_cap>=0))throw std::invalid_argument("invalid grp_real parameters");
 if(c.shield_stuck_escape) {
 if(c.shield_fix!=0)throw std::invalid_argument("shield_stuck_escape requires shield_fix=0");
 release_=std::make_unique<ShieldStuckRelease>(c.escape,p.half_width,p.half_length,p.bounds_margin,p.wheelbase,p.shield_speed,p.ttc_floor);
 release_->diagnostics(c.diagnostics);
 }
 if(c.vis_s.size()!=c.vis_v.size())throw std::invalid_argument("visibility dimensions");
 if(c.vis_cap_auto!=0 && c.vis_cap_auto!=1)throw std::invalid_argument("vis_cap_auto must be 0 or 1");
 if(!(std::isfinite(c.vis_cap_a_lat)&&c.vis_cap_a_lat>0 &&
      std::isfinite(c.vis_cap_swerve)&&c.vis_cap_swerve>0 &&
      std::isfinite(c.vis_cap_a_dec)&&c.vis_cap_a_dec>0 &&
      std::isfinite(c.vis_cap_vmin)&&c.vis_cap_vmin>0 &&
      std::isfinite(c.vis_cap_max_dist)&&c.vis_cap_max_dist>0 && c.vis_cap_k_step>0))
  throw std::invalid_argument("invalid automatic visibility parameters");
 if(c.vis_cap_auto && c.vis_s.empty() &&
    !(std::isfinite(p.v_max)&&p.v_max>0 && c.vis_cap_vmin<=p.v_max &&
      std::isfinite(c.vis_cap_scale)&&c.vis_cap_scale>0))
  throw std::invalid_argument("invalid automatic visibility limits");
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
 if(x!=x_ || y!=y_ || l!=left_ || r!=right_) {fault_=true;return false;}
 if(close(v,vx_))return true;
 auto prepared=track_->prepare_speed_profile(v);planner_->apply_speed_profile(std::move(prepared));
 vx_=std::move(v);++generation_;return true;
 }
 auto track=std::make_unique<TrackGeometry>(x,y,v,l,r);
 Array vis_s,vis_v;
 std::optional<VisibilityStats> vis_stats;
 if(c_.vis_cap_auto && c_.vis_s.empty()) {
  const auto& tr=track->data();
  const auto sight=sight_distance(tr,c_.vis_cap_max_dist,c_.vis_cap_k_step);
  if(tr.n<=0 || sight.size()!=static_cast<std::size_t>(tr.n) ||
     !(std::isfinite(tr.spacing)&&tr.spacing>0))throw std::runtime_error("invalid visibility track");
  const double pi=std::acos(-1.0);
  const double k=std::sqrt(2.0*c_.vis_cap_a_lat/(pi*pi*c_.vis_cap_swerve));
  if(!std::isfinite(k))throw std::runtime_error("invalid visibility coefficient");
  vis_s.resize(sight.size());vis_v.resize(sight.size());
  for(std::size_t i=0;i<sight.size();++i) {
   if(!std::isfinite(sight[i]) || sight[i]<0)throw std::runtime_error("invalid sight distance");
   vis_s[i]=i*tr.spacing;vis_v[i]=std::max(c_.vis_cap_vmin,k*sight[i]);
   if(!std::isfinite(vis_v[i]))throw std::runtime_error("invalid visibility cap");
  }
  // Two backward laps propagate braking limits across the closing edge.
  for(int lap=0;lap<2;++lap)for(std::size_t j=vis_v.size();j>0;--j) {
   const std::size_t i=j-1,next=(i+1)%vis_v.size();
   const double reachable=std::hypot(vis_v[next],std::sqrt(2.0*c_.vis_cap_a_dec*tr.spacing));
   vis_v[i]=std::min(vis_v[i],reachable);
  }
  VisibilityStats stats;stats.count=vis_v.size();stats.min_cap=vis_v[0]*c_.vis_cap_scale;
  std::size_t below=0;
  for(std::size_t i=0;i<vis_v.size();++i) {
   const double cap=vis_v[i]*c_.vis_cap_scale;
   if(!std::isfinite(cap))throw std::runtime_error("invalid scaled visibility cap");
   if(cap<stats.min_cap){stats.min_cap=cap;stats.min_s=vis_s[i];}
   if(cap<p_.v_max)++below;
  }
  stats.below_vmax_ratio=static_cast<double>(below)/stats.count;vis_stats=stats;
 }
 auto group=std::make_unique<GroupPlanner>(track->data(),options(p_,c_));
 auto planner=make_planner(*track,p_,std::uint64_t(c_.seed));
 planner->bind_group_planner(*group,evaluate);
 x_=std::move(x);y_=std::move(y);left_=std::move(l);right_=std::move(r);vx_=std::move(v);
 track_=std::move(track);group_=std::move(group);planner_=std::move(planner);
 if(vis_stats){c_.vis_s=std::move(vis_s);c_.vis_v=std::move(vis_v);visibility_stats_=vis_stats;}
 ++generation_;return true;
 }catch(const std::exception&){return false;}
}
void ControlCore::pose(double x,double y,double yaw,double time){pose_=State{x,y,yaw,0};pose_time_=time;}
void ControlCore::refresh(){obstacles_=c_.raw_obstacles&&raw_?merge_obstacles(published_,raw_->confirmed(),track_->data()):published_;}
void ControlCore::tracked(std::vector<Obstacle> obs){published_=std::move(obs);refresh();}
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
std::optional<std::pair<double,double>> ControlCore::diagnostic_frenet() const {
 if(!track_ || !planner_ || !std::isfinite(diag_.x) || !std::isfinite(diag_.y))return {};
 try { auto idx=planner_->current_idx(); int hint=idx ? *idx : track_->locate(diag_.x,diag_.y);
 auto p=track_->project(diag_.x,diag_.y,hint);return std::make_pair(p.s,p.d); } catch(...) { return {}; }
}
std::optional<Drive> ControlCore::control(double now) {
 if(c_.diagnostics)diag_=Diagnostics{};
 if(fault_)return emit(0,0,now,true);
 if(!planner_ || !pose_ || !velocity_)return {};
 if(now-*pose_time_>c_.state_timeout)return emit(0,0,now,true);
 try {
 State state=*pose_;state.v=std::max(*velocity_,0.);
 if(c_.diagnostics){diag_.x=state.x;diag_.y=state.y;diag_.yaw=state.yaw;diag_.v=state.v;}
 if(!std::isfinite(state.x)||!std::isfinite(state.y)||!std::isfinite(state.yaw)||!std::isfinite(*velocity_))throw std::runtime_error("nonfinite state");
 if(last_step_)since_shift_+=now-*last_step_;
 last_step_=now;bool shift=since_shift_>=p_.dt;
 if(shift)since_shift_=std::min(since_shift_-p_.dt,p_.dt);
 double steer_now=steering_.estimate(now);State plan_state=state;
 if(c_.delay_comp_s>0) {
 auto prediction=predict_state(state,steer_now,steering_.target_angle(),last_accel_,c_.delay_comp_s,p_.wheelbase,p_.v_max,p_.steer_max,p_.steer_rate_max);
 plan_state=prediction.first;steer_now=prediction.second;
 }
 auto result=planner_->step(plan_state,obstacles_,shift,steer_now);
 if(c_.diagnostics){diag_.accel=result.accel;diag_.min_ttc=result.min_ttc;diag_.shield=result.shield;diag_.forced_stop=0;
 if(result.traj.size()>1)diag_.plan_v0=result.traj[1][3];
 if(!result.traj.empty()){diag_.plan_vmin=result.traj[0][3];for(const auto& p:result.traj)diag_.plan_vmin=std::min(diag_.plan_vmin,p[3]);}}
 if(!std::isfinite(result.steer)||!std::isfinite(result.accel)||!std::isfinite(result.speed))throw std::runtime_error("nonfinite planner command");
 double steer=std::clamp(lowpass(last_steer_,result.steer,c_.steer_lpf_alpha),-p_.steer_max,p_.steer_max);
 last_steer_=steer;last_accel_=result.accel;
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
 if(c_.diagnostics){diag_.forced_stop=forced;diag_.mppi_speed=speed;}
 if(release_){auto creep=release_->consider(now,state,pr.s,pr.d,steer,true,result.accel,result.min_ttc,obstacles_,track_->data(),projector(*track_),forced);if(creep)speed=std::max(speed,*creep);}
 }else {
 if(release_){release_->reset();release_->not_shield();}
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
 if(c_.diagnostics && !result.shield)diag_.mppi_speed=speed;
 if(c_.cond_decel&&!obstacles_.empty()){auto pr=project();speed=std::min(speed,cond_decel_cap(track_->data(),pr.s,pr.d,obstacles_,p_.half_width,p_.half_length,c_.cd_a_dec,c_.cd_margin,c_.cd_vmin,c_.cd_lat));}
 if(!c_.vis_s.empty()) {
 auto pr=project();std::vector<std::pair<double,double>> points;
 double length=track_->data().length;
 for(std::size_t i=0;i<c_.vis_s.size();++i){double s=std::fmod(c_.vis_s[i],length);if(s<0)s+=length;points.push_back({s,c_.vis_v[i]});}
 std::stable_sort(points.begin(),points.end());
 auto first=points.front(),last=points.back();points.insert(points.begin(),{last.first-length,last.second});points.push_back({first.first+length,first.second});
 auto hi=std::upper_bound(points.begin(),points.end(),pr.s,[](double s,const auto& x){return s<x.first;});
 auto lo=hi-1;double v=lo->second+(hi->second-lo->second)*(pr.s-lo->first)/(hi->first-lo->first);
 const double cap=v*c_.vis_cap_scale;
 if(c_.diagnostics)diag_.vis_cap=cap;
 speed=std::min(speed,cap);
 }
 if(c_.unstick_s>0) {
 if(state.v>.1||!moved_)moved_=now;
 if(now-*moved_>c_.unstick_s&&!until_)until_=now+c_.unstick_hold_s;
 if(until_){if(now<*until_)speed=std::max(speed,c_.unstick_speed);else{until_.reset();moved_=now;}}
 }
 if(c_.start_cap_s>0){if(!first_)first_=now;if(now-*first_<c_.start_cap_s)speed=std::min(speed,c_.start_speed_cap);}
 if(!std::isfinite(steer)||!std::isfinite(speed))throw std::runtime_error("nonfinite final command");
 return emit(steer,speed,now);
 }catch(const std::exception&){fault_=true;return emit(0,0,now,true);}
}
}
