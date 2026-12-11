#include "control_core.hpp"
#include "group_evaluator.hpp"
#include "escape_track.hpp"
#include "cond_decel.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace mppi_racer::b {
namespace {
// close 함수는 주성호 담당
bool close(const Array& a,const Array& b) {
 if(a.size()!=b.size())return false;
 for(std::size_t i=0;i<a.size();++i)if(!(std::abs(a[i]-b[i])<=1e-8+1e-5*std::abs(b[i])))return false;
 return true;
}
// options 함수는 주성호 담당
Options options(const MPPIParams& p,const NodeConfig& c) {
 Options o;o.half_width=p.footprint ? p.fp_half_width+p.fp_margin : p.half_width;o.range=p.grp_range;o.gap=p.grp_gap;o.c_pref=p.grp_c_pref;o.c_min=p.grp_c_min;
 o.kappa_max=p.grp_kappa_max;o.shift_ay=p.grp_shift_ay;o.release=p.grp_release;o.clip=p.grp_clip;
 o.clip_margin=p.grp_clip_margin;o.switching=p.grp_switch;o.switch_margin=p.grp_switch_margin;
 o.switch_lock=p.grp_switch_lock;o.clearance=p.grp_clearance;o.cl_thr=p.grp_cl_thr;o.cl_w=p.grp_cl_w;
 // grp_real 이후 계획기 확장 옵션은 장주원 담당
 o.real=c.grp_real==1;o.hw_real=c.grp_hw_real;o.front=p.fp_front;o.rear=p.fp_rear;o.err_shift=c.grp_err_shift;o.err_speed=c.grp_err_speed;o.err_cap=c.grp_err_cap;o.diag=c.grp_diag==1;o.alt_diag=c.grp_alt_diag==1;o.merge=c.grp_merge;o.ramp_k=c.grp_ramp_k;o.pair_w=c.grp_pair_w;o.lock_override=c.grp_lock_override;o.cl_release=c.grp_cl_release;o.os=c.grp_os;o.new_margin=c.grp_new_margin;o.new_front=c.grp_new_front;o.new_move=c.grp_new_move;o.commit=c.grp_commit;o.merge_cap=c.grp_merge_cap;o.tight_thr=c.grp_tight_thr;o.roomy_margin=c.grp_roomy_margin;o.commit_fit=c.grp_commit_fit;o.switch_hold=c.grp_switch_hold;o.tight_body=c.grp_tight_body;o.kappa_soft=c.grp_kappa_soft;o.switch_prog=c.grp_switch_prog;o.lock_break=c.grp_lock_break;o.cl_each=c.grp_cl_each;o.lock_roomier=c.grp_lock_roomier;o.switch_reach=c.grp_switch_reach;o.keep_release=c.grp_keep_release;o.exit_reach=c.grp_exit_reach;o.exit_ms=p.obs_margin_s;o.tight_all=c.grp_tight_all;o.sliver_w=c.grp_sliver_w;o.keep_line=c.grp_keep_line;o.no_zigzag=c.grp_no_zigzag;o.reach_geo=c.grp_reach_geo;o.geo_grade=c.grp_geo_grade;o.between_fit=c.grp_between_fit;o.merge_stage=c.grp_merge_stage;o.sliver_geo=c.grp_sliver_geo;o.reach_grade=c.grp_reach_grade;o.between=c.grp_between;o.exit_hold=c.grp_exit_hold;return o;
}
// rule_profile 함수는 장주원 담당
// fast_prof rule profile; with fast_sight_min, capped at the waypoint speed on the short-sight points (blind).
PreparedSpeedProfile rule_profile(TrackGeometry& t,const NodeConfig& c,const std::vector<bool>& blind,const Array& vx) {
 Array cap;
 if(!blind.empty()) {
  const Array wp=t.resample_speed(vx);
  cap.assign(wp.size(),std::numeric_limits<double>::infinity());
  for(std::size_t i=0;i<wp.size() && i<blind.size();++i)if(blind[i])cap[i]=std::max(wp[i],0.0);
 }
 return t.prepare_rule_profile(c.fast_a_lat,c.fast_a_acc,c.fast_a_dec,c.fast_v_top,cap);
}
// rule_profile 함수는 장주원 담당
// fast_revert_win: the same rule profile, also capped at the waypoint speed on the spans [s0, s1] (track s, may wrap).
PreparedSpeedProfile rule_profile(TrackGeometry& t,const NodeConfig& c,const std::vector<bool>& blind,const Array& vx,
                                  const std::vector<std::pair<double,double>>& spans) {
 if(spans.empty())return rule_profile(t,c,blind,vx);
 const Array wp=t.resample_speed(vx);
 Array cap(wp.size(),std::numeric_limits<double>::infinity());
 for(std::size_t i=0;i<wp.size() && i<blind.size();++i)if(blind[i])cap[i]=std::max(wp[i],0.0);
 const double h=t.data().spacing;const long long n=static_cast<long long>(wp.size());
 for(const auto& [s0,s1]:spans) {
  const long long i0=static_cast<long long>(std::floor(s0/h)),i1=static_cast<long long>(std::ceil(s1/h));
  for(long long i=i0;i<=i1 && i-i0<n;++i){const auto k=static_cast<std::size_t>(((i%n)+n)%n);cap[k]=std::max(wp[k],0.0);}
 }
 return t.prepare_rule_profile(c.fast_a_lat,c.fast_a_acc,c.fast_a_dec,c.fast_v_top,cap);
}
}
// ControlCore::ControlCore 함수는 주성호 담당
ControlCore::ControlCore(MPPIParams p,NodeConfig c):p_(p),c_(c),steering_(p.steer_rate_max) {
 if(!(std::isfinite(c.control_rate)&&c.control_rate>0&&p.dt>0&&p.horizon>0&&p.samples>0&&c.k_accel>0&&c.k_brake>0&&
 c.state_timeout>0&&c.steer_lpf_alpha>=0&&c.steer_lpf_alpha<=1))throw std::invalid_argument("invalid control parameters");
 if(c.grp_real!=0 && c.grp_real!=1)throw std::invalid_argument("grp_real must be 0 or 1");
 // arc_escape 옵션은 장주원 담당
 if(!(c.arc_escape_s>=0) || (c.arc_escape_s>0 && !(c.arc_escape_v>0 && c.arc_escape_max>0 && c.arc_escape_margin>=0)))
  throw std::invalid_argument("arc_escape_s must be >= 0, and with it arc_escape_v, arc_escape_max > 0 and arc_escape_margin >= 0");
 if(!(c.arc_escape_sv>=0 && c.arc_escape_cap>=0 && c.arc_escape_guard>=0) || (c.arc_escape_guard>0 && !(c.arc_escape_guard_v>0)))
  throw std::invalid_argument("arc_escape_sv, arc_escape_cap, arc_escape_guard must be >= 0, and arc_escape_guard_v > 0 with the guard");
 if(!(c.arc_escape_mem>=0) || (c.arc_escape_lost!=0 && c.arc_escape_lost!=1))
  throw std::invalid_argument("arc_escape_mem must be >= 0 and arc_escape_lost 0 or 1");
 if(!(c.arc_escape_link>=0))throw std::invalid_argument("arc_escape_link must be >= 0");
 if(!(c.obs_keep>=0))throw std::invalid_argument("obs_keep must be >= 0");
 // grp_forget 옵션은 장주원 담당
 if(!(c.grp_forget>=0))throw std::invalid_argument("grp_forget must be >= 0");
 if(!(c.brake_mu>=0) || !(c.brake_k>0))throw std::invalid_argument("brake_mu must be >= 0 and brake_k > 0");
 if(c.arc_escape_guard_cmd!=0 && c.arc_escape_guard_cmd!=1)throw std::invalid_argument("arc_escape_guard_cmd must be 0 or 1");
 if(c.grp_cl_each!=0 && c.grp_cl_each!=1)throw std::invalid_argument("grp_cl_each must be 0 or 1");
 if(c.grp_keep_line<0 || c.grp_keep_line>2)throw std::invalid_argument("grp_keep_line must be 0, 1 or 2");
 if(c.grp_tight_all!=0 && c.grp_tight_all!=1)throw std::invalid_argument("grp_tight_all must be 0 or 1");
 if(!(c.grp_sliver_w>=0))throw std::invalid_argument("grp_sliver_w must be >= 0");
 if(c.grp_no_zigzag<0 || c.grp_no_zigzag>4)throw std::invalid_argument("grp_no_zigzag must be 0 to 4");
 if(c.grp_sliver_geo<0 || c.grp_sliver_geo>2)throw std::invalid_argument("grp_sliver_geo must be 0 to 2");
 if(c.grp_reach_geo<0 || c.grp_reach_geo>5)throw std::invalid_argument("grp_reach_geo must be 0 to 5");
 if(!(c.grp_geo_grade>=0) || !(c.grp_geo_grade<1))throw std::invalid_argument("grp_geo_grade must be in [0,1)");
 if(c.grp_between_fit!=0 && c.grp_between_fit!=1)throw std::invalid_argument("grp_between_fit must be 0 or 1");
 if(c.grp_merge_stage!=0 && c.grp_merge_stage!=1)throw std::invalid_argument("grp_merge_stage must be 0 or 1");
 if(!(c.grp_reach_grade>=0) || !(c.grp_reach_grade<1))throw std::invalid_argument("grp_reach_grade must be in [0,1)");
 if(c.grp_between<0 || c.grp_between>1)throw std::invalid_argument("grp_between must be 0 or 1");
 if(c.grp_exit_hold<0 || c.grp_exit_hold>2)throw std::invalid_argument("grp_exit_hold must be 0 to 2");
 if(c.grp_settle!=0 && c.grp_settle!=1)throw std::invalid_argument("grp_settle must be 0 or 1");
 if(c.grp_lock_roomier!=0 && c.grp_lock_roomier!=1)throw std::invalid_argument("grp_lock_roomier must be 0 or 1");
 if(c.grp_switch_reach!=0 && c.grp_switch_reach!=1)throw std::invalid_argument("grp_switch_reach must be 0 or 1");
 if(c.grp_keep_release!=0 && c.grp_keep_release!=1)throw std::invalid_argument("grp_keep_release must be 0 or 1");
 if(c.grp_exit_reach<0 || c.grp_exit_reach>3)throw std::invalid_argument("grp_exit_reach must be 0, 1, 2 or 3");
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
 if((c.fast_prof!=0 && c.fast_prof!=1) || (c.fast_revert!=0 && c.fast_revert!=1))throw std::invalid_argument("fast_prof and fast_revert must be 0 or 1");
 if(c.fast_revert_cut!=0 && c.fast_revert_cut!=1)throw std::invalid_argument("fast_revert_cut must be 0 or 1");
 if(c.fast_revert_sel!=0 && c.fast_revert_sel!=1)throw std::invalid_argument("fast_revert_sel must be 0 or 1");
 if(!(std::isfinite(c.fast_revert_win)&&c.fast_revert_win>=0))throw std::invalid_argument("fast_revert_win must be finite and nonnegative");
 if(c.fast_prof && !(std::isfinite(c.fast_a_lat)&&c.fast_a_lat>0 && std::isfinite(c.fast_a_acc)&&c.fast_a_acc>0 &&
    std::isfinite(c.fast_a_dec)&&c.fast_a_dec>0 && std::isfinite(c.fast_v_top)&&c.fast_v_top>0 &&
    std::isfinite(c.fast_revert_hold)&&c.fast_revert_hold>=0 && std::isfinite(c.fast_sight_min)&&c.fast_sight_min>=0))throw std::invalid_argument("invalid fast profile parameters");
}
// ControlCore::waypoints 함수는 주성호 담당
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
 // fast_prof / fast_revert_win 옵션은 장주원 담당
 // fast_prof in its rule mode keeps the rule speeds (with fast_sight_min the short-sight caps follow the new speeds at once);
 // the new waypoint speeds are used everywhere from the next revert on.
 if(!c_.fast_prof || (fast_reverted_ && c_.fast_revert_win<=0)){auto prepared=track_->prepare_speed_profile(v);planner_->apply_speed_profile(std::move(prepared));}
 else if(!fast_short_.empty())planner_->apply_speed_profile(rule_profile(*track_,c_,fast_short_,v));
 vx_=std::move(v);fast_dirty_=c_.fast_revert_win>0;++generation_;return true;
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
 std::vector<bool> fast_short;
 // fast_sight_min 옵션은 장주원 담당
 if(c_.fast_prof && c_.fast_sight_min>0) {
  // Short-sight points (blind corners) are fixed once per track; their caps follow the waypoint speeds.
  const auto sight=sight_distance(track->data());
  fast_short.resize(sight.size());
  for(std::size_t i=0;i<sight.size();++i)fast_short[i]=sight[i]<c_.fast_sight_min;
 }
 if(c_.fast_prof)planner->apply_speed_profile(rule_profile(*track,c_,fast_short,v));
 x_=std::move(x);y_=std::move(y);left_=std::move(l);right_=std::move(r);vx_=std::move(v);
 track_=std::move(track);group_=std::move(group);planner_=std::move(planner);fast_short_=std::move(fast_short);
 if(vis_stats){c_.vis_s=std::move(vis_s);c_.vis_v=std::move(vis_v);visibility_stats_=vis_stats;}
 ++generation_;return true;
 }catch(const std::exception&){return false;}
}
// ControlCore::pose 함수는 주성호 담당
void ControlCore::pose(double x,double y,double yaw,double time){pose_=State{x,y,yaw,0};pose_time_=time;
 if(c_.pose_lead_s>0){yaw_hist_.push_back({time,yaw});if(yaw_hist_.size()>8)yaw_hist_.erase(yaw_hist_.begin());}}
// ControlCore::refresh 함수는 주성호 담당
void ControlCore::refresh(){obstacles_=c_.raw_obstacles&&raw_?merge_obstacles(published_,raw_->confirmed(),track_->data()):published_;}
// ControlCore::tracked 함수는 주성호 담당
void ControlCore::tracked(std::vector<Obstacle> obs){if(!c_.raw_obstacles && perception_frames_<1000)++perception_frames_;published_=std::move(obs);refresh();}
// ControlCore::raw 함수는 주성호 담당
void ControlCore::raw(double now,const std::vector<std::array<double,4>>& det) {
 if(!c_.raw_obstacles || !track_)return;
 if(perception_frames_<1000)++perception_frames_;
 if(!raw_ || raw_generation_!=generation_) {
 RawConfig config;config.confirm_frames=c_.raw_confirm_frames;config.min_size=c_.raw_min_size;
 raw_=std::make_unique<RawConfirmer>(track_->data(),config);raw_generation_=generation_;
 }
 auto idx=planner_->current_idx();
 raw_->update(now,det,idx?std::optional<double>(*idx*track_->data().spacing):std::nullopt);refresh();
}
// settled_for 함수는 장주원 담당
bool settled_for(double d,double heading_error,double ahead,double target,double clearance) {
 const double half=.5*clearance;
 return std::abs(d-target)<=half && std::abs(d+std::tan(heading_error)*std::max(ahead,0.)-target)<=half;
}
// ControlCore::emit 함수는 주성호 담당
Drive ControlCore::emit(double steer,double speed,double now,bool stop) {
 steering_.command(steer,now);if(release_)release_->observe(speed);return {steer,speed,stop};
}
// ControlCore::diagnostic_frenet 함수는 장주원 담당
std::optional<std::pair<double,double>> ControlCore::diagnostic_frenet() const {
 if(!track_ || !planner_ || !std::isfinite(diag_.x) || !std::isfinite(diag_.y))return {};
 try { auto idx=planner_->current_idx(); int hint=idx ? *idx : track_->locate(diag_.x,diag_.y);
 auto p=track_->project(diag_.x,diag_.y,hint);return std::make_pair(p.s,p.d); } catch(...) { return {}; }
}
// ControlCore::control 함수는 주성호 담당
std::optional<Drive> ControlCore::control(double now) {
 if(c_.diagnostics)diag_=Diagnostics{};
 if(fault_)return emit(0,0,now,true);
 if(!planner_ || !pose_ || !velocity_)return {};
 if(now-*pose_time_>c_.state_timeout)return emit(0,0,now,true);
 // start_wait_s 옵션은 장주원 담당
 if(c_.start_wait_s>0 && !started_) {
 // Hold at the start until perception is alive: an obstacle right in front cannot be seen before that.
 if(!wait_from_)wait_from_=now;
 const int need=c_.raw_obstacles?std::max(c_.raw_confirm_frames,1):1;
 if(perception_frames_>=need || now-*wait_from_>=c_.start_wait_s)started_=true;else return emit(0,0,now,true);
 }
 try {
 State state=*pose_;state.v=std::max(*velocity_,0.);
 if(c_.diagnostics){diag_.x=state.x;diag_.y=state.y;diag_.yaw=state.yaw;diag_.v=state.v;}
 if(!std::isfinite(state.x)||!std::isfinite(state.y)||!std::isfinite(state.yaw)||!std::isfinite(*velocity_))throw std::runtime_error("nonfinite state");
 // obs_keep 옵션은 장주원 담당
 if(c_.obs_keep>0) {   // st16: a shrunk box is replaced by its last whole view
  const auto& tr=*track_;
  obs_keep_.erase(std::remove_if(obs_keep_.begin(),obs_keep_.end(),[&](const auto& m){return now-m.t>c_.obs_keep+1e-9;}),obs_keep_.end());
  std::vector<Obstacle> out;out.reserve(obstacles_.size());
  for(const auto& b:obstacles_) {
   const double bl=std::max(tr.s_diff(b.s_end,b.s_start),0.),bw=b.d_hi-b.d_lo;ObsKeep* hit=nullptr;
   for(auto& m:obs_keep_) {
    const double ml=std::max(tr.s_diff(m.box.s_end,m.box.s_start),0.),b0=tr.s_diff(b.s_start,m.box.s_start),b1=b0+bl;
    if(b1<-.2 || b0>ml+.2 || b.d_hi<m.box.d_lo-.2 || b.d_lo>m.box.d_hi+.2)continue;
    hit=&m;break;
   }
   if(!hit){obs_keep_.push_back({b,bw,bl,now});out.push_back(b);continue;}
   hit->t=now;hit->maxw=std::max(hit->maxw,bw);hit->maxl=std::max(hit->maxl,bl);
   if(bw>=.6*hit->maxw && bl>=.6*hit->maxl){hit->box=b;out.push_back(b);}else out.push_back(hit->box);
  }
  obstacles_=std::move(out);
 }
 // grp_forget 옵션은 장주원 담당
 if(c_.grp_forget>0 && group_) {   // grp_forget: no obstacle in view for grp_forget s: see GroupPlanner::forget_plan
  if(!obstacles_.empty())obs_seen_=now;else if(obs_seen_ && now-*obs_seen_>=c_.grp_forget-1e-9)group_->forget_plan();
 }
 if(last_step_)since_shift_+=now-*last_step_;
 last_step_=now;bool shift=since_shift_>=p_.dt;
 if(shift)since_shift_=std::min(since_shift_-p_.dt,p_.dt);
 double steer_now=steering_.estimate(now);State plan_state=state;
 // pose_lead_s 옵션은 장주원 담당
 if(c_.pose_lead_s>0) {   // st30: start from where the car is now (see NodeConfig)
  const double lead=std::clamp(now-*pose_time_+c_.pose_lead_s,0.,.2),rmax=p_.v_max*std::tan(p_.steer_max)/p_.wheelbase;
  double r=0;
  for(int k=int(yaw_hist_.size())-2;k>=0;--k) {
   const double dt=yaw_hist_.back().first-yaw_hist_[k].first;
   if(dt>=.035){r=std::remainder(yaw_hist_.back().second-yaw_hist_[k].second,2*std::acos(-1.))/dt;break;}
  }
  r=std::clamp(r,-rmax,rmax);
  const int n=std::max(1,int(std::ceil(lead/.01)));const double h=lead/n;
  for(int i=0;i<n;++i){const double ym=plan_state.yaw+.5*r*h;plan_state.x+=plan_state.v*std::cos(ym)*h;plan_state.y+=plan_state.v*std::sin(ym)*h;plan_state.yaw+=r*h;}
 } else if(c_.delay_comp_s>0) {
 auto prediction=predict_state(state,steer_now,steering_.target_angle(),last_accel_,c_.delay_comp_s,p_.wheelbase,p_.v_max,p_.steer_max,p_.steer_rate_max);
 plan_state=prediction.first;steer_now=prediction.second;
 }
 if(c_.fast_prof && c_.fast_revert) {
  // fast_revert / fast_revert_sel / fast_revert_win 옵션은 장주원 담당
  // Obstacles tracked: back to the waypoint speeds, held fast_revert_hold s after the last one so a dropped frame does not flip it.
  // fast_revert_sel: only an obstacle near the band the car is going to drive counts (see the option).
  auto near_band=[&]() {
   const auto at=track_->project(state.x,state.y,planner_->current_idx().value_or(track_->locate(state.x,state.y)));
   double lo=std::min(0.,at.d),hi=std::max(0.,at.d);
   if(group_ && group_->last_plan())for(double kd:group_->last_plan()->knots_d){lo=std::min(lo,kd);hi=std::max(hi,kd);}
   for(const auto& o:obstacles_) {
    if(track_->s_diff(o.s_end,at.s)<-p_.half_length)continue;   // already behind the car
    if(std::max(o.d_lo-hi,lo-o.d_hi)-p_.half_width<p_.obs_margin_d)return true;
   }
   return false;
  };
  if(c_.fast_revert_win>0) {
   // fast_revert_win: waypoint speeds only around the counted obstacles (see the option), on the rule profile.
   const auto at=track_->project(state.x,state.y,planner_->current_idx().value_or(track_->locate(state.x,state.y)));
   double lo=std::min(0.,at.d),hi=std::max(0.,at.d);
   if(group_ && group_->last_plan())for(double kd:group_->last_plan()->knots_d){lo=std::min(lo,kd);hi=std::max(hi,kd);}
   std::vector<std::pair<double,double>> spans;
   for(const auto& o:obstacles_) {
    if(track_->s_diff(o.s_end,at.s)<-p_.half_length)continue;   // already behind the car
    if(c_.fast_revert_sel && std::max(o.d_lo-hi,lo-o.d_hi)-p_.half_width>=p_.obs_margin_d)continue;
    if(c_.fast_revert_tight && group_ && group_->roomy())continue;   // fast_revert_tight: a roomy pass keeps the fast profile
    spans.push_back({o.s_start-c_.fast_revert_win,o.s_end+p_.half_length});
   }
   if(!spans.empty()){fast_seen_=now;fast_spans_=std::move(spans);}
   const bool revert=fast_seen_ && now-*fast_seen_<=c_.fast_revert_hold;
   if(!revert)fast_spans_.clear();
   if(fast_dirty_ || fast_spans_!=fast_applied_) {
    planner_->swap_speed_profile(rule_profile(*track_,c_,fast_short_,vx_,fast_spans_));
    fast_applied_=fast_spans_;fast_dirty_=false;
   }
   if(revert!=fast_reverted_){fast_reverted_=revert;fast_cut_=revert && c_.fast_revert_cut;}
  } else {
  if(!obstacles_.empty() && (!c_.fast_revert_sel || near_band()))fast_seen_=now;
  const bool revert=fast_seen_ && now-*fast_seen_<=c_.fast_revert_hold;
  if(revert!=fast_reverted_) {
   planner_->swap_speed_profile(revert?track_->prepare_speed_profile(vx_):rule_profile(*track_,c_,fast_short_,vx_));
   fast_reverted_=revert;
   fast_cut_=revert && c_.fast_revert_cut;   // armed when the revert switches on, dropped when it switches off
  }
  }
 }
 auto result=planner_->step(plan_state,obstacles_,shift,steer_now);
 if(c_.diagnostics){diag_.accel=result.accel;diag_.min_ttc=result.min_ttc;diag_.shield=result.shield;diag_.forced_stop=0;
 if(result.traj.size()>1)diag_.plan_v0=result.traj[1][3];
 if(!result.traj.empty()){diag_.px0=result.traj[0][0];diag_.py0=result.traj[0][1];}
 if(result.traj.size()>10){diag_.px5=result.traj[5][0];diag_.py5=result.traj[5][1];diag_.px10=result.traj[10][0];diag_.py10=result.traj[10][1];}
 if(!result.traj.empty()){diag_.plan_vmin=result.traj[0][3];for(const auto& p:result.traj)diag_.plan_vmin=std::min(diag_.plan_vmin,p[3]);}}
 if(!std::isfinite(result.steer)||!std::isfinite(result.accel)||!std::isfinite(result.speed))throw std::runtime_error("nonfinite planner command");
 double steer=std::clamp(lowpass(last_steer_,result.steer,c_.steer_lpf_alpha),-p_.steer_max,p_.steer_max);
 last_steer_=steer;last_accel_=result.accel;
 auto project=[&](){int hint=planner_->current_idx().value_or(track_->locate(state.x,state.y));return track_->project(state.x,state.y,hint);};
 double speed;
 const bool roomy=group_ && group_->roomy();
 const double allow=(c_.plan_speed && group_)?std::max(group_->speed_allow(),p_.shield_speed):std::numeric_limits<double>::infinity();
 const bool tight=c_.shield_tight_floor>0 && !roomy && result.min_ttc<c_.shield_tight_floor;   // not a roomy pass: original threshold
 if(c_.diagnostics && tight)diag_.shield=1;
 if(result.shield || tight) {
 if(result.traj.size()<2)throw std::runtime_error("short trajectory");
 int n=std::min(std::max(c_.speed_lookahead_steps,1),int(result.traj.size())-1);
 double safe=p_.shield_speed;
 if(roomy && std::isfinite(allow))safe=std::max(safe,allow);   // a roomy plan: the speed its shifts can be driven at
 if(c_.shield_prop && roomy && p_.ttc_floor>0 && std::isfinite(result.min_ttc))safe=std::max(safe,state.v*std::clamp(result.min_ttc/p_.ttc_floor,0.,1.));
 speed=costs::shield_command(state.v,std::max(result.traj[n][3],0.),safe,c_.shield_fix);
 bool forced=false;auto pr=project();
 if(c_.shield_stop_dist>0)for(auto o:obstacles_) {
 double ahead=track_->s_diff(o.s_start,pr.s)-p_.half_length;
 if(pr.d+p_.half_width>o.d_lo && pr.d-p_.half_width<o.d_hi && 0<ahead && ahead<c_.shield_stop_dist){speed=0;forced=true;break;}
 }
 if(c_.shield_hold && !forced)speed=std::max(speed,std::min(p_.shield_speed,std::max(result.traj[n][3],0.)));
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
 if(!(result.shield || tight) && std::isfinite(allow))speed=std::min(speed,allow);
 if(c_.diagnostics && !result.shield)diag_.mppi_speed=speed;
 // grp_settle 옵션은 장주원 담당
 if(c_.grp_settle && group_ && p_.shield_speed>0) {
  // grp_settle: once the shield has slowed the car for a plan with a tight gap, stay at the shield speed until the car
  // has settled into the gap line (position and heading); released when settled or when that gap is behind
  const auto gap=group_->tight_next();
  if(!gap)settle_hold_=false;
  else {
   if(result.shield || tight)settle_hold_=true;
   if(settle_hold_) {
    const auto pr=project();
    const double heading=std::remainder(state.yaw-track_->data().psi[pr.idx],2*std::acos(-1.));
    if(settled_for(pr.d,heading,(*gap)[0],(*gap)[1],(*gap)[2]))settle_hold_=false;else speed=std::min(speed,p_.shield_speed);
   }
  }
 }
 if(fast_cut_) {   // fast_revert_cut: down to the waypoint speed at once, until the car has reached it
  if(auto idx=planner_->current_idx()) {
   const double waypoint=planner_->speed_profile(*idx);
   if(state.v<=waypoint)fast_cut_=false;else speed=std::min(speed,waypoint);
  }
 }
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
 // arc_escape 옵션은 장주원 담당
 if(c_.arc_escape_s>0) {
  // arc_escape: see NodeConfig
  if(obstacles_.empty()){esc_from_.reset();esc_goal_.reset();esc_k1_.reset();}
  else {
   const auto pr=project();
   const double heading=std::remainder(state.yaw-track_->data().psi[pr.idx],2*std::acos(-1.));
   if(!esc_goal_){if(state.v<.1){if(!esc_from_)esc_from_=now;}else esc_from_.reset();}
   const bool start=!esc_goal_ && esc_from_ && now-*esc_from_>=c_.arc_escape_s-1e-9;
   ArcEscapeOptions o;o.kappa_max=std::tan(p_.steer_max)/p_.wheelbase;o.margin=c_.arc_escape_margin;
   o.front=p_.fp_front;o.rear=p_.fp_rear;o.half_width=p_.fp_half_width;
   if(c_.arc_escape_sv>0) {                                  // the wheels turn at sv rad/s from where they are
    o.kappa0=std::tan(last_steer_)/p_.wheelbase;
    o.krate=c_.arc_escape_sv/(std::max(std::max(c_.arc_escape_v,state.v),.3)*p_.wheelbase);
   }
   o.cap=c_.arc_escape_cap;if(esc_k1_)o.k1_pref=*esc_k1_;o.goal_link=c_.arc_escape_link;
   const std::vector<Obstacle> eobs=c_.arc_escape_mem>0?arc_escape_remember(*track_,esc_mem_,obstacles_,now,c_.arc_escape_mem):obstacles_;
   bool guard=false;
   if(!esc_goal_ && !start && c_.arc_escape_guard>0 && state.v>=.1 && state.v<c_.arc_escape_guard_v
      && (!c_.arc_escape_guard_cmd || speed<c_.arc_escape_guard_v))   // guard_cmd: not while the command speeds up
    guard=!arc_escape_way_after(*track_,pr.s,pr.d,heading,std::tan(steer)/p_.wheelbase,
                                std::max(state.v,speed)*c_.arc_escape_guard,eobs,o);
   if(start||guard||esc_goal_) {
    const auto path=find_arc_escape(*track_,pr.s,pr.d,heading,eobs,o);
    int dg=-1;
    if(start||guard) {
     if(path && path->goal_ds>0){esc_goal_=pr.s+path->goal_ds;esc_start_=now;esc_k1_.reset();}
     else if(start){esc_from_=now;dg=5;}                     // no way (or nothing ahead): wait, then look again
    }                                                        // the guard with no way from here either leaves it to the MPPI
    if(esc_goal_) {
     const bool done=now-*esc_start_>c_.arc_escape_max+1e-9 || track_->s_diff(pr.s,*esc_goal_)>=0 || (path && path->goal_ds<=0);
     if(done){esc_goal_.reset();esc_from_.reset();esc_k1_.reset();dg=0;}
     else if(path){steer=std::clamp(std::atan(path->k1*p_.wheelbase),-p_.steer_max,p_.steer_max);last_steer_=steer;
                   speed=std::max(c_.arc_escape_v,guard?state.v:0.);esc_k1_=path->k1;dg=guard?6:4;}
     else if(c_.arc_escape_lost){esc_goal_.reset();esc_from_.reset();esc_k1_.reset();dg=7;}   // lost the way: back to the MPPI
     else{speed=0;dg=5;}                                     // blocked on the way: stand, the next ticks look again
    }
    if(c_.diagnostics && dg>=0)diag_.forced_stop=dg;
   }
  }
 }
 if(c_.brake_mu>0 && speed<state.v && (result.shield || tight)) {   // brake_mu: no hard shield brake in a turn (see NodeConfig)
  const double alat=state.v*state.v*std::abs(std::tan(steer))/p_.wheelbase;
  const double room=std::max(std::sqrt(std::max(c_.brake_mu*c_.brake_mu-alat*alat,0.)),4.);
  speed=std::max(speed,state.v-room/c_.brake_k);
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
