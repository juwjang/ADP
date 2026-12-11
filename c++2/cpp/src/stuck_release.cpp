#include "stuck_release.hpp"
#include "frenet.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
namespace mppi_racer::b {
// ShieldStuckRelease::ShieldStuckRelease 함수는 주성호 담당
ShieldStuckRelease::ShieldStuckRelease(EscapeConfig c,double hw,double hl,double m,double wb,double ss,double tf)
:c_(c),hw_(hw),hl_(hl),margin_(m),wheelbase_(wb),shield_speed_(ss),ttc_floor_(tf) {
 if(!(0<c.ttc_min && c.ttc_min<tf && 0<c.speed_min && c.speed_min<=c.speed && c.speed<=ss &&
 c.hold_s>0 && c.predict_s>0 && c.ahead_min>0 && c.pred_gap_min>0))
 throw std::invalid_argument("invalid shield-stuck release parameters");
}
// ShieldStuckRelease::reset 함수는 주성호 담당
void ShieldStuckRelease::reset(){state_.hold_start.reset();state_.hold_pos_s.reset();state_.active=false;}
// ShieldStuckRelease::consider 함수는 주성호 담당
std::optional<double> ShieldStuckRelease::consider(double now,const State& st,double s,double d,double steer,
 bool shield,double accel,double ttc,const std::vector<Obstacle>& obs,const Track& tr,const Projector& project,bool stop) {
 auto& q=state_;if(diagnostics_)q.last_details=EscapeDetails{};double v=std::max(st.v,0.);
 if(q.last_t && (now<=*q.last_t || now-*q.last_t>.15)){reset();reason("interval_reset");}
 q.last_t=now;
 if(!shield || stop || obs.empty() || !std::isfinite(accel) || accel<c_.accel_min){
  reset();reason(!shield?"not_shield":stop?"forced_stop":obs.empty()?"no_obstacles":"accel_low");return {}; }
 if(!q.active) {
  if(v>c_.v_max || !q.last_speed || *q.last_speed>c_.v_max || ttc>=ttc_floor_){reset();reason(v>c_.v_max?"speed_high":(!q.last_speed || *q.last_speed>c_.v_max)?"prev_cmd_high":"ttc_ok");return {};}
  if(!q.hold_start){q.hold_start=now;q.hold_pos_s=s;}
  else if(std::abs(detail::difference(s,*q.hold_pos_s,tr))>c_.stationary_s_max){q.hold_start=now;q.hold_pos_s=s;}
  if(now-*q.hold_start<c_.hold_s){reason("timer_not_expired");return {};}
 } else if(v>=c_.speed){reset();reason("speed_high");return {};}
 if(!std::isfinite(ttc) || ttc<c_.ttc_min){if(q.active)reset();reason("ttc_low");return {};}
 for(int i=0;i<5;++i) {
  double speed=i==4?c_.speed_min:c_.speed+i*((c_.speed_min-c_.speed)/4.);
  auto result=safe(st,s,d,steer,obs,tr,project,speed);q.last_details=result.second;
  if(result.first){q.active=true;q.last_details.values["creep_speed"]=speed;reason("released");return speed;}
  if(q.last_details.reason!="predicted_wall" && q.last_details.reason!="predicted_gap")break;
 }
 reset();return {};
}
// ShieldStuckRelease::safe 함수는 주성호 담당
std::pair<bool,EscapeDetails> ShieldStuckRelease::safe(const State& st,double s,double d,double steer,
 const std::vector<Obstacle>& obs,const Track& tr,const Projector& project,double speed) const {
 int idx=detail::index(s,tr);
 double wall=std::min(tr.d_left[idx]-hw_-d,tr.d_right[idx]-hw_+d);
 EscapeDetails out;
 if(wall<c_.wall_min){out.reason="wall";out.values["wall_min"]=wall;return {false,out};}
 bool left=true,right=true,blocking=false;
 double ahead_min=INFINITY,gap_min=INFINITY;
 for(auto o:obs) {
  double ahead=detail::difference(o.s_start,s,tr)-hl_,behind=-detail::difference(o.s_end,s,tr)-hl_;
  double gd=std::max(o.d_lo-d,d-o.d_hi)-hw_;
  gap_min=std::min(gap_min,std::hypot(std::max(std::max(ahead,behind),0.),std::max(gd,0.)));
  if(0<ahead && ahead<4) {
   auto oi=detail::index(.5*(o.s_start+o.s_end),tr);
   left &= tr.d_left[oi]-margin_-o.d_hi-2*hw_>=c_.corridor_min;
   right &= tr.d_right[oi]-margin_+o.d_lo-2*hw_>=c_.corridor_min;
   if(gd<0){blocking=true;ahead_min=std::min(ahead_min,ahead);}
  }
 }
 out.values={{"ahead_min",ahead_min},{"gap_min",gap_min},{"wall_min",wall}};
 out.flags={{"corridor_left",left},{"corridor_right",right}};
 if(!blocking || ahead_min<c_.ahead_min || gap_min<c_.ahead_min || !(left||right)){
 out.reason=!blocking?"no_blocking_obstacle":ahead_min<c_.ahead_min?"ahead_gap":gap_min<c_.ahead_min?"box_gap":"corridor";return {false,out};}
 double x=st.x,y=st.y,yaw=st.yaw;
 auto base=project(x,y,idx);idx=base.index;
 double dt=std::min(.10,c_.predict_s/3.),t=0,pg=gap_min,pw=wall;
 while(t<c_.predict_s-1e-9) {
  double step=std::min(dt,c_.predict_s-t);
  x+=speed*std::cos(yaw)*step;y+=speed*std::sin(yaw)*step;
  yaw+=speed*std::tan(steer)/wheelbase_*step;
  auto p=project(x,y,idx);idx=p.index;
  double ps=detail::modulo(s+detail::difference(p.s,base.s,tr),tr.length),pd=d+p.d-base.d;
  auto wi=detail::index(ps,tr);
  double w=std::min(tr.d_left[wi]-hw_-pd,tr.d_right[wi]-hw_+pd);pw=std::min(pw,w);
  if(w<c_.wall_min){out.reason="predicted_wall";out.values["predicted_wall_min"]=w;return {false,out};}
  for(auto o:obs) {
   double ahead=detail::difference(o.s_start+o.vs*(t+step),ps,tr)-hl_;
   double behind=-detail::difference(o.s_end+o.vs*(t+step),ps,tr)-hl_;
   double gd=std::max(o.d_lo+o.vd*(t+step)-pd,pd-(o.d_hi+o.vd*(t+step)))-hw_;
   pg=std::min(pg,std::hypot(std::max(std::max(ahead,behind),0.),std::max(gd,0.)));
  }
  if(pg<c_.pred_gap_min){out.reason="predicted_gap";out.values["predicted_gap_min"]=pg;return {false,out};}
  t+=step;
 }
 out.values["predicted_gap_min"]=pg;out.values["predicted_wall_min"]=pw;out.reason="allowed";
 return {true,out};
}
}
