#include "group_planner.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <tuple>
namespace mppi_racer::b {
namespace {
constexpr double pi=3.14159265358979323846;
double mod(double x,double n) {return x-n*std::floor(x/n);}
double even(double x) {double f=std::floor(x),r=x-f; return f+(r>.5 || (r==.5 && std::fmod(f,2)!=0));}
double interp(const Array& s,const Array& d,double x) {
 auto it=std::upper_bound(s.begin(),s.end(),x);
 auto k=std::clamp<std::ptrdiff_t>(it-s.begin()-1,0,s.size()-2);
 double f=std::clamp((x-s[k])/std::max(s[k+1]-s[k],1e-6),0.,1.);
 return d[k]+(d[k+1]-d[k])*.5*(1-std::cos(pi*f));
}
}
Corridor corridor_at(const Track& tr,double s,double d,const std::vector<Obstacle>& obstacles,
                     const std::vector<int>& sides,double hw,double front,double rear) {
 double left=INFINITY,right=INFINITY;
 for(double offset:{-rear,(front-rear)*.5,front}) {
  auto idx=std::size_t(even(mod(s+offset,tr.length)/tr.spacing))%tr.n;
  left=std::min(left,tr.d_left[idx]);right=std::min(right,tr.d_right[idx]);
 }
 const double wall_lo=-right+hw,wall_hi=left-hw;
 double obs_lo=-INFINITY,obs_hi=INFINITY;
 for(std::size_t i=0;i<obstacles.size();++i){const auto& o=obstacles[i];
  double a=mod(o.s_start-s+tr.length*.5,tr.length)-tr.length*.5;
  double b=mod(o.s_end-s+tr.length*.5,tr.length)-tr.length*.5;
  if(a>b){if(a>0)a-=tr.length;else b+=tr.length;}
  if(a>front || b< -rear)continue;
  int side=i<sides.size()?sides[i]:0;if(!side)side=d>=.5*(o.d_lo+o.d_hi)?1:-1;
  if(side>0)obs_lo=std::max(obs_lo,o.d_hi+hw);else obs_hi=std::min(obs_hi,o.d_lo-hw);
 }
 return {std::max(wall_lo,obs_lo),std::min(wall_hi,obs_hi),wall_lo,wall_hi,obs_lo,obs_hi};
}
double dref(const Array& s,const Array& d,double x) {
 if(s.size()<2 || s.size()!=d.size()) throw std::invalid_argument("knot lengths");
 for(std::size_t i=0;i<s.size();++i)
  if(!std::isfinite(s[i]) || !std::isfinite(d[i]) || (i && s[i]<=s[i-1])) throw std::invalid_argument("invalid knots");
 return interp(s,d,x);
}
GroupPlanner::GroupPlanner(const Track& t,Options p):tr_(t),p_(p) {
 if(!std::isfinite(p.err_cap) || p.err_cap<0)throw std::invalid_argument("invalid err_cap");
 if(t.n<=0 || !(t.length>0) || !(t.spacing>0) ||
 t.d_left.size()!=std::size_t(t.n) || t.d_right.size()!=std::size_t(t.n) || t.kappa.size()!=std::size_t(t.n))
 throw std::invalid_argument("track dimensions");
}
double GroupPlanner::diff(double a,double b) const {return mod(a-b+tr_.length*.5,tr_.length)-tr_.length*.5;}
std::size_t GroupPlanner::index(double s) const {return std::size_t(even(mod(s,tr_.length)/tr_.spacing))%tr_.n;}
std::pair<double,double> GroupPlanner::limits(double s) const {
 auto i=index(s);return {-tr_.d_right[i]+p_.half_width+p_.clip_margin,tr_.d_left[i]-p_.half_width-p_.clip_margin};
}
double GroupPlanner::ramp(double cs,double a,double da,double b,double db,double start) const {
 double over=0;
 for(std::size_t i=0;;++i) {
 double x=a+i*.1;if(x>=b+1e-9) break;
 if(x<start-1e-9) continue;
 double f=std::clamp((x-start)/std::max(b-start,1e-6),0.,1.);
 double d=da+(db-da)*.5*(1-std::cos(pi*f)); auto lim=limits(cs+x);
 over=std::max({over,d-lim.second,lim.first-d});
 } return over;
}
std::optional<GroupPlan> GroupPlanner::plan(double cs,double cd,double v,const std::vector<Obstacle>& obs) {
 auto t0=std::chrono::steady_clock::now(); GroupPlanner copy=*this;
 diag_=GroupDiag{};ad_=AltDiag{};diag_first_remembered_=false;diag_fixed_cost_=NAN;
 diag_.active=p_.diag!=0;diag_.real_active=p_.real==1;last_=plan_impl(cs,cd,v,obs);
 if(p_.diag && p_.alt_diag && diag_first_remembered_) {
  copy.p_.alt_diag=0;copy.diag_force_first_=-diag_force_first_;copy.diag_=GroupDiag{};copy.ad_=AltDiag{};
  copy.ad_.dir=copy.diag_force_first_;copy.ad_.run=true;copy.ad_.cmem=diag_fixed_cost_;copy.plan_impl(cs,cd,v,obs);ad_=copy.ad_;
 } diag_force_first_=0;ad_.ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();return last_;
}
std::optional<GroupPlan> GroupPlanner::plan_impl(double cs,double cd,double v,const std::vector<Obstacle>& obs) {
 struct Row {double a,b;Obstacle o;int fixed=0;bool in_force=true;std::optional<std::pair<double,double>> target[2];};
 std::vector<Row> rows;
 for(auto o:obs) {double a=diff(o.s_start,cs),b=diff(o.s_end,cs);if(b>0 && a<=p_.range) rows.push_back({a,b,o});}
 mem_.erase(std::remove_if(mem_.begin(),mem_.end(),[&](auto m){return diff(m.s,cs)<=-1;}),mem_.end());
 if(rows.empty())return {};
 std::stable_sort(rows.begin(),rows.end(),[](auto a,auto b){return a.a<b.a;});
 std::size_t count=1;while(count<rows.size() && rows[count].a-rows[count-1].b<=p_.gap)++count;rows.resize(count);
 bool fixed=false,near=false;
 for(auto& r:rows) {
 auto o=r.o;double sc=.5*(o.s_start+o.s_end),dc=.5*(o.d_lo+o.d_hi);
 if(p_.force_s1>p_.force_s0){double m=mod(sc,tr_.length);r.in_force=m>=p_.force_s0&&m<=p_.force_s1;}
 for(auto m:mem_)if(std::abs(diff(m.s,sc))<.6 && std::abs(m.d-dc)<.6)r.fixed=m.side;
 fixed|=r.fixed!=0;near|=r.fixed!=0 && r.a<p_.switch_lock;
 double wl=INFINITY,wr=INFINITY;
 for(int j=0;j<5;++j){auto id=index(o.s_start+(o.s_end-o.s_start)*j/4.);wl=std::min(wl,tr_.d_left[id]);wr=std::min(wr,tr_.d_right[id]);}
 for(int k=0;k<2;++k) {double free=k==0?wl-o.d_hi-2*p_.half_width:o.d_lo+wr-2*p_.half_width;
 if(free<2*p_.c_min)continue;double c=std::min(p_.c_pref,free/2);
 r.target[k]=std::make_pair(k==0?o.d_hi+p_.half_width+c:o.d_lo-p_.half_width-c,c);}
 }
 if(!ad_.run && rows[0].fixed){diag_first_remembered_=true;diag_force_first_=rows[0].fixed;}
 alt_[0]=alt_[1]=1e300;bool force_on=p_.force_side!=0;
 auto search=[&](bool use_fixed) {
 std::optional<GroupPlan> best;std::vector<int> combo(count);
 const int si=use_fixed?0:1;if(p_.diag && !use_fixed)diag_.free_run=true;
 std::function<void(std::size_t)> visit=[&](std::size_t j) {
 if(j<count){for(int k=0;k<2;++k){int side=k==0?1:-1;if(ad_.run && j==0 && side!=diag_force_first_)continue;int fk=j==0?k:(combo[0]==1?0:1);
 if(!rows[j].target[k]){if(p_.diag)++diag_.search[si][fk].no_target;continue;}
 if(force_on && rows[j].in_force && side!=p_.force_side){if(p_.diag)++diag_.search[si][fk].force;continue;}
 if(use_fixed && rows[j].fixed && rows[j].fixed!=side){if(p_.diag)++diag_.search[si][fk].fixed;continue;}
 combo[j]=side;visit(j+1);}return;}
 GroupPlan out{{0},{cd},combo,0,int(count),0};double ps=0,pd=cd,minc=INFINITY,minc_s=std::numeric_limits<double>::quiet_NaN();
 double speed=std::max(v,1.);
 double first_dd=NAN,first_L=NAN,first_ks=NAN;int first_reach=-1;
 Array run_targets;std::vector<std::size_t> run_lengths;
 std::vector<std::tuple<double,double,double>> achieved_shifts;double last_shift=0;
 if(p_.merge) {
 run_targets.resize(count);run_lengths.resize(count);
 for(std::size_t begin=0;begin<count;) {
 std::size_t end=begin+1;while(end<count && combo[end]==combo[begin])++end;
 double target=rows[begin].target[combo[begin]==1?0:1]->first;
 for(std::size_t j=begin+1;j<end;++j) {
 double t=rows[j].target[combo[j]==1?0:1]->first;
 target=combo[begin]>0?std::max(target,t):std::min(target,t);
 }
 for(std::size_t j=begin;j<end;++j){run_targets[j]=target;run_lengths[j]=end-begin;}
 begin=end;
 }
 }
 for(std::size_t i=0;i<count;++i) {
 auto r=rows[i];auto tc=*r.target[combo[i]==1?0:1];double dt=tc.first,c=tc.second;
 double own_target=dt;
 if(p_.merge)dt=run_targets[i];
 if(!p_.merge){if(p_.diag && c<minc)minc_s=.5*(r.o.s_start+r.o.s_end);minc=std::min(minc,c);}
 double ka=std::max(r.a-.3,ps+.2),kb=r.b+.3,dd=dt-pd,start=ps,viol=0;
 if(p_.clip) {
 double lo=-INFINITY,hi=INFINITY;
 for(int z=0;z<7;++z){auto lim=limits(cs+ka+(kb-ka)*z/6.);lo=std::max(lo,lim.first);hi=std::min(hi,lim.second);}
 double shortage;
 if(combo[i]>0){dt=std::min(dt,hi);shortage=r.o.d_hi+p_.half_width+p_.c_min-dt;}
 else {dt=std::max(dt,lo);shortage=dt-(r.o.d_lo-p_.half_width-p_.c_min);}
 if(shortage>1e-9){if(p_.clip<2){if(p_.diag)++diag_.search[si][combo[0]==1?0:1].clip_ramp;return;}viol+=shortage;}
 dd=dt-pd;double xmax=ka-.05;
 if(p_.clip>=2)xmax=std::min(xmax,ka-std::max(std::sqrt(pi*pi*std::abs(dd)*speed*speed/(2*p_.shift_ay)),.3));
 bool found=false;for(double x=ps;x<=xmax;x+=.25)if(ramp(cs,ps,pd,ka,dt,x)<=1e-9){start=x;found=true;break;}
 if(!found){if(p_.clip<2){if(p_.diag)++diag_.search[si][combo[0]==1?0:1].clip_ramp;return;}double bo=INFINITY;for(double x=ps;x<=std::max(xmax,ps);x+=.25){double ov=ramp(cs,ps,pd,ka,dt,x);if(ov<bo-1e-9){start=x;bo=ov;}}viol+=bo;}
 }
 if(p_.merge) {
 if(run_lengths[i]>1)c+=combo[i]*(dt-own_target);
 if(p_.diag && c<minc)minc_s=.5*(r.o.s_start+r.o.s_end);minc=std::min(minc,c);
 }
 double ds=std::max(ka-start,.2),ks=pi*pi*std::abs(dd)/(2*ds*ds),k=tr_.kappa[index(.5*(r.o.s_start+r.o.s_end))];
 double ke=1-k*dt<.1?INFINITY:std::abs(k/(1-k*dt));if(ke>p_.kappa_max){if(p_.diag)++diag_.search[si][combo[0]==1?0:1].curvature;return;}
 double pen=std::max(speed*speed*ks/p_.shift_ay-1,0.)+std::max(ks/p_.kappa_max-1,0.)+std::max((ke+ks)/p_.kappa_hard-1,0.);
 if(p_.ramp_k) {
 double ke_ramp=0;
 auto sample=[&](double x) {
 double w=std::clamp((x-start)/ds,0.,1.),cw=std::cos(pi*w);
 double d=pd+dd*.5*(1-cw),road=tr_.kappa[index(cs+x)];
 double eff=1-road*d<.1?INFINITY:road/(1-road*d);
 double d2=dd*(pi*pi/(2*ds*ds))*cw;
 ke_ramp=std::max(ke_ramp,std::abs(eff+d2));
 };
 // np.arange uses the rounded difference (start + step) - start.
 const double step=(start+.1)-start;
 const auto samples=static_cast<std::size_t>(std::ceil((ka-start)/.1));
 for(std::size_t z=0;z<samples;++z)sample(start+z*step);
 sample(ka);
 pen=std::max(speed*speed*ks/p_.shift_ay-1,0.)+std::max(ks/p_.kappa_max-1,0.)+std::max(ke_ramp/p_.kappa_hard-1,0.);
 }
 if(ad_.run && i==0){
  first_dd=dd;first_L=ka-start;first_ks=first_L>0?pi*pi*std::abs(dd)/(2*first_L*first_L):NAN;
  if(std::isfinite(cs)&&std::isfinite(cd)&&std::isfinite(v)&&std::isfinite(dt)&&std::isfinite(first_ks)&&std::isfinite(p_.kappa_max)&&std::isfinite(p_.kappa_hard)&&std::isfinite(p_.shift_ay)){
   double mx=0;bool valid=true;auto sample_reach=[&](double x){double w=std::clamp((x-start)/first_L,0.,1.);double cw=std::cos(pi*w);double d=pd+dd*.5*(1-cw);double road=tr_.kappa[index(cs+x)];double eff=1-road*d<.1?INFINITY:road/(1-road*d);double kp=std::abs(eff+dd*pi*pi/(2*first_L*first_L)*cw);if(!std::isfinite(kp))valid=false;else mx=std::max(mx,kp);};
   const double step=(start+.1)-start;const auto n=static_cast<std::size_t>(std::ceil(first_L/.1));for(std::size_t z=0;z<n;++z)sample_reach(start+z*step);sample_reach(ka);
   if(valid)first_reach=first_ks<=p_.kappa_max && mx<=p_.kappa_hard && speed*speed*first_ks<=p_.shift_ay && ramp(cs,ps,pd,ka,dt,start)<=1e-9;
  }
 }
 if(p_.real==1){if(std::abs(dd)>1e-12)last_shift=dd;achieved_shifts.emplace_back(ka,kb,last_shift);}
 out.cost+=std::abs(dd)+p_.w_clear*std::max(p_.c_pref-c,0.)+2*pen+6*viol;
 if(start>ps+1e-6){out.knots_s.push_back(start);out.knots_d.push_back(pd);}
 out.knots_s.insert(out.knots_s.end(),{ka,kb});out.knots_d.insert(out.knots_d.end(),{dt,dt});ps=kb;pd=dt;
 }
 if(p_.pair_w!=0.0 && p_.c_pref>0.0) {
 for(std::size_t i=0;i+1<count;++i) {
 const auto& a=rows[i];const auto& b=rows[i+1];double width;
 if(combo[i]==-1 && combo[i+1]==1 && a.o.d_lo>b.o.d_hi)width=a.o.d_lo-b.o.d_hi;
 else if(combo[i]==1 && combo[i+1]==-1 && a.o.d_hi<b.o.d_lo)width=b.o.d_lo-a.o.d_hi;
 else continue;
 double c_pair=(width-2*p_.half_width)/2;
 double deficit=std::clamp((p_.c_pref-c_pair)/p_.c_pref,0.,1.);
 double sep=std::max(b.a-a.b,0.);
 double proximity=p_.gap>0?std::clamp(1-sep/p_.gap,0.,1.):double(sep==0);
 out.cost+=p_.pair_w*deficit*proximity;
 }
 }
 out.knots_s.push_back(ps+p_.release);out.knots_d.push_back(0);
 for(std::size_t i=1;i<out.knots_s.size();++i)out.knots_s[i]=std::max(out.knots_s[i],out.knots_s[i-1]+.05);
 double diag_mc=minc,diag_ms=minc_s,diag_cl=0;
 double real_mc=std::numeric_limits<double>::quiet_NaN(),err=std::numeric_limits<double>::quiet_NaN(),release_mc=std::numeric_limits<double>::quiet_NaN();
 double body_extra=real_mc,error_extra=real_mc,width_extra=real_mc; bool capped_extra=false;
 if(p_.real==1){
  double body_min=INFINITY,width_min=INFINITY,effective_min=INFINITY,release_min=INFINITY;
  double max_error=0,error_at_min=0;bool capped_at_min=false;std::vector<int> eval_sides(obs.size(),0);
  for(std::size_t oi=0;oi<obs.size();++oi)for(std::size_t j=0;j<count;++j){const auto& a=obs[oi];const auto& b=rows[j].o;
   if(a.s_start==b.s_start && a.s_end==b.s_end && a.d_lo==b.d_lo && a.d_hi==b.d_hi){eval_sides[oi]=combo[j];break;}}
  const double end=std::max(ps,.1)+p_.release;
  for(std::size_t i=0;i*.1<end;++i){double s=i*.1,d=interp(out.knots_s,out.knots_d,s)*(1.+p_.os);
   auto c=corridor_at(tr_,cs+s,d,obs,eval_sides,p_.hw_real,p_.front,p_.rear);
   double geometric=std::min(c.hi-d,d-c.lo);body_min=std::min(body_min,geometric);width_min=std::min(width_min,c.hi-c.lo);
   double last_delta=0;for(const auto& shift:achieved_shifts)if(s+1e-9>=std::get<0>(shift) && s<=std::get<1>(shift)+1e-9)last_delta=std::get<2>(shift);if(s>=ps)last_delta=last_shift;
   double shift_error=p_.err_shift*std::abs(last_delta);bool capped=p_.err_cap>0 && shift_error>p_.err_cap;
   double e=last_delta==0?0:(capped?p_.err_cap:shift_error)+p_.err_speed*std::max(v,0.);max_error=std::max(max_error,e);
   double left=c.wall_hi-d-(last_delta>0?e:0),right=d-c.wall_lo-(last_delta<0?e:0);
   double effective=std::min({left,right,c.obs_hi-d,d-c.obs_lo});
   if(effective<effective_min){effective_min=effective;diag_ms=cs+s;error_at_min=e;capped_at_min=capped;}
   if(s>=ps)release_min=std::min(release_min,effective);
  }
  real_mc=body_min;err=max_error;release_mc=release_min;diag_mc=effective_min;
  diag_cl=p_.cl_w*std::max(p_.cl_thr-diag_mc,0.);out.cost+=diag_cl;
  // Store auxiliary values for the selected minimum-cost candidate below.
  body_extra=body_min;error_extra=error_at_min;width_extra=width_min;capped_extra=capped_at_min;
 } else if(p_.clearance){double mc=minc;const double cl_end=std::max(ps,.1)+(p_.cl_release?p_.release:0.);for(std::size_t i=0;i*.1<cl_end;++i){double s=i*.1,d=interp(out.knots_s,out.knots_d,s)*(1.+p_.os);auto l=limits(cs+s);double next=std::min({mc,l.second+p_.clip_margin-d,d-l.first+p_.clip_margin});if(p_.diag && next<mc)diag_ms=cs+s;mc=next;}diag_mc=mc;diag_cl=p_.cl_w*std::max(p_.cl_thr-mc,0.);out.cost+=diag_cl;}
 if(p_.diag){auto& q=diag_.search[si][combo[0]==1?0:1];++q.complete;if(out.cost<q.cost){q.cost=out.cost;q.clearance_cost=diag_cl;q.min_clearance=diag_mc;q.min_s=diag_ms;q.real_clearance=real_mc;q.err_margin=err;q.release_clearance=release_mc;q.body_clearance=body_extra;q.directional_error=error_extra;q.corridor_width=width_extra;q.applied_error=error_extra;q.error_capped=capped_extra;}}
 if(ad_.run && (!best || out.cost<best->cost)){ad_.complete=true;ad_.cost=out.cost;ad_.cl_cost=diag_cl;ad_.min_clear=diag_mc;ad_.min_s=diag_ms;ad_.dd=first_dd;ad_.L=first_L;ad_.kshift=first_ks;ad_.reach=first_reach;}
 if(!best || out.cost<best->cost)best=out;
 {int fk=combo[0]==1?0:1;alt_[fk]=std::min(alt_[fk],out.cost);}
 };visit(0);if(!best && force_on){force_on=false;visit(0);force_on=true;}return best;
 };
 if(ad_.run){search(false);return {};}
 auto best=search(true);if(best)diag_fixed_cost_=best->cost;if(!best || (p_.switching && fixed && (!near || std::isfinite(p_.lock_override)))){auto free=search(false);const double margin=near?p_.lock_override:p_.switch_margin;if(!best || (free && free->cost+margin<best->cost))best=free;}
 if(!best)return {};
 for(std::size_t i=0;i<count;++i){auto o=rows[i].o;double s=.5*(o.s_start+o.s_end),d=.5*(o.d_lo+o.d_hi);bool hit=false;
 for(auto& m:mem_)if(std::abs(diff(m.s,s))<.6 && std::abs(m.d-d)<.6){m={s,d,best->sides[i]};hit=true;}
 if(!hit)mem_.push_back({s,d,best->sides[i]});}
 return best;
}
}
