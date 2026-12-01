#include "group_planner.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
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
double dref(const Array& s,const Array& d,double x) {
 if(s.size()<2 || s.size()!=d.size()) throw std::invalid_argument("knot lengths");
 for(std::size_t i=0;i<s.size();++i)
  if(!std::isfinite(s[i]) || !std::isfinite(d[i]) || (i && s[i]<=s[i-1])) throw std::invalid_argument("invalid knots");
 return interp(s,d,x);
}
GroupPlanner::GroupPlanner(const Track& t,Options p):tr_(t),p_(p) {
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
 last_=plan_impl(cs,cd,v,obs);return last_;
}
std::optional<GroupPlan> GroupPlanner::plan_impl(double cs,double cd,double v,const std::vector<Obstacle>& obs) {
 struct Row {double a,b;Obstacle o;int fixed=0;std::optional<std::pair<double,double>> target[2];};
 std::vector<Row> rows;
 for(auto o:obs) {double a=diff(o.s_start,cs),b=diff(o.s_end,cs);if(b>0 && a<=p_.range) rows.push_back({a,b,o});}
 mem_.erase(std::remove_if(mem_.begin(),mem_.end(),[&](auto m){return diff(m.s,cs)<=-1;}),mem_.end());
 if(rows.empty())return {};
 std::stable_sort(rows.begin(),rows.end(),[](auto a,auto b){return a.a<b.a;});
 std::size_t count=1;while(count<rows.size() && rows[count].a-rows[count-1].b<=p_.gap)++count;rows.resize(count);
 bool fixed=false,near=false;
 for(auto& r:rows) {
 auto o=r.o;double sc=.5*(o.s_start+o.s_end),dc=.5*(o.d_lo+o.d_hi);
 for(auto m:mem_)if(std::abs(diff(m.s,sc))<.6 && std::abs(m.d-dc)<.6)r.fixed=m.side;
 fixed|=r.fixed!=0;near|=r.fixed!=0 && r.a<p_.switch_lock;
 double wl=INFINITY,wr=INFINITY;
 for(int j=0;j<5;++j){auto id=index(o.s_start+(o.s_end-o.s_start)*j/4.);wl=std::min(wl,tr_.d_left[id]);wr=std::min(wr,tr_.d_right[id]);}
 for(int k=0;k<2;++k) {double free=k==0?wl-o.d_hi-2*p_.half_width:o.d_lo+wr-2*p_.half_width;
 if(free<2*p_.c_min)continue;double c=std::min(p_.c_pref,free/2);
 r.target[k]=std::make_pair(k==0?o.d_hi+p_.half_width+c:o.d_lo-p_.half_width-c,c);}
 }
 auto search=[&](bool use_fixed) {
 std::optional<GroupPlan> best;std::vector<int> combo(count);
 std::function<void(std::size_t)> visit=[&](std::size_t j) {
 if(j<count){for(int k=0;k<2;++k){int side=k==0?1:-1;if(!rows[j].target[k] || (use_fixed && rows[j].fixed && rows[j].fixed!=side))continue;combo[j]=side;visit(j+1);}return;}
 GroupPlan out{{0},{cd},combo,0,int(count),0};double ps=0,pd=cd,minc=INFINITY;
 double speed=std::max(v,1.);
 Array run_targets;std::vector<std::size_t> run_lengths;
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
 if(!p_.merge)minc=std::min(minc,c);
 double ka=std::max(r.a-.3,ps+.2),kb=r.b+.3,dd=dt-pd,start=ps,viol=0;
 if(p_.clip) {
 double lo=-INFINITY,hi=INFINITY;
 for(int z=0;z<7;++z){auto lim=limits(cs+ka+(kb-ka)*z/6.);lo=std::max(lo,lim.first);hi=std::min(hi,lim.second);}
 double shortage;
 if(combo[i]>0){dt=std::min(dt,hi);shortage=r.o.d_hi+p_.half_width+p_.c_min-dt;}
 else {dt=std::max(dt,lo);shortage=dt-(r.o.d_lo-p_.half_width-p_.c_min);}
 if(shortage>1e-9){if(p_.clip<2)return;viol+=shortage;}
 dd=dt-pd;double xmax=ka-.05;
 if(p_.clip>=2)xmax=std::min(xmax,ka-std::max(std::sqrt(pi*pi*std::abs(dd)*speed*speed/(2*p_.shift_ay)),.3));
 bool found=false;for(double x=ps;x<=xmax;x+=.25)if(ramp(cs,ps,pd,ka,dt,x)<=1e-9){start=x;found=true;break;}
 if(!found){if(p_.clip<2)return;double bo=INFINITY;for(double x=ps;x<=std::max(xmax,ps);x+=.25){double ov=ramp(cs,ps,pd,ka,dt,x);if(ov<bo-1e-9){start=x;bo=ov;}}viol+=bo;}
 }
 if(p_.merge) {
 if(run_lengths[i]>1)c+=combo[i]*(dt-own_target);
 minc=std::min(minc,c);
 }
 double ds=std::max(ka-start,.2),ks=pi*pi*std::abs(dd)/(2*ds*ds),k=tr_.kappa[index(.5*(r.o.s_start+r.o.s_end))];
 double ke=1-k*dt<.1?INFINITY:std::abs(k/(1-k*dt));if(ke>p_.kappa_max)return;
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
 if(p_.clearance){double mc=minc;for(std::size_t i=0;i*.1<std::max(ps,.1);++i){double s=i*.1,d=interp(out.knots_s,out.knots_d,s);auto l=limits(cs+s);mc=std::min({mc,l.second+p_.clip_margin-d,d-l.first+p_.clip_margin});}out.cost+=p_.cl_w*std::max(p_.cl_thr-mc,0.);}
 if(!best || out.cost<best->cost)best=out;
 };visit(0);return best;
 };
 auto best=search(true);if(!best || (p_.switching && fixed && (!near || std::isfinite(p_.lock_override)))){auto free=search(false);const double margin=near?p_.lock_override:p_.switch_margin;if(!best || (free && free->cost+margin<best->cost))best=free;}
 if(!best)return {};
 for(std::size_t i=0;i<count;++i){auto o=rows[i].o;double s=.5*(o.s_start+o.s_end),d=.5*(o.d_lo+o.d_hi);bool hit=false;
 for(auto& m:mem_)if(std::abs(diff(m.s,s))<.6 && std::abs(m.d-d)<.6){m={s,d,best->sides[i]};hit=true;}
 if(!hit)mem_.push_back({s,d,best->sides[i]});}
 return best;
}
}
