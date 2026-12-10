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
// mod 함수는 주성호 담당
double mod(double x,double n) {return x-n*std::floor(x/n);}
// even 함수는 주성호 담당
double even(double x) {double f=std::floor(x),r=x-f; return f+(r>.5 || (r==.5 && std::fmod(f,2)!=0));}
// interp 함수는 주성호 담당
double interp(const Array& s,const Array& d,double x) {
 auto it=std::upper_bound(s.begin(),s.end(),x);
 auto k=std::clamp<std::ptrdiff_t>(it-s.begin()-1,0,s.size()-2);
 double f=std::clamp((x-s[k])/std::max(s[k+1]-s[k],1e-6),0.,1.);
 return d[k]+(d[k+1]-d[k])*.5*(1-std::cos(pi*f));
}
}
// corridor_at 함수는 장주원 담당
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
// dref 함수는 주성호 담당
double dref(const Array& s,const Array& d,double x) {
 if(s.size()<2 || s.size()!=d.size()) throw std::invalid_argument("knot lengths");
 for(std::size_t i=0;i<s.size();++i)
  if(!std::isfinite(s[i]) || !std::isfinite(d[i]) || (i && s[i]<=s[i-1])) throw std::invalid_argument("invalid knots");
 return interp(s,d,x);
}
// GroupPlanner::GroupPlanner 함수는 주성호 담당
GroupPlanner::GroupPlanner(const Track& t,Options p):tr_(t),p_(p) {
 if(!std::isfinite(p.err_cap) || p.err_cap<0)throw std::invalid_argument("invalid err_cap");
 if(t.n<=0 || !(t.length>0) || !(t.spacing>0) ||
 t.d_left.size()!=std::size_t(t.n) || t.d_right.size()!=std::size_t(t.n) || t.kappa.size()!=std::size_t(t.n))
 throw std::invalid_argument("track dimensions");
}
// GroupPlanner::diff 함수는 주성호 담당
double GroupPlanner::diff(double a,double b) const {return mod(a-b+tr_.length*.5,tr_.length)-tr_.length*.5;}
// GroupPlanner::index 함수는 주성호 담당
std::size_t GroupPlanner::index(double s) const {return std::size_t(even(mod(s,tr_.length)/tr_.spacing))%tr_.n;}
// GroupPlanner::limits 함수는 주성호 담당
std::pair<double,double> GroupPlanner::limits(double s) const {
 auto i=index(s);return {-tr_.d_right[i]+p_.half_width+p_.clip_margin,tr_.d_left[i]-p_.half_width-p_.clip_margin};
}
// GroupPlanner::ramp 함수는 주성호 담당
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
// GroupPlanner::plan 함수는 장주원 담당
std::optional<GroupPlan> GroupPlanner::plan(double cs,double cd,double v,const std::vector<Obstacle>& obs) {
 auto t0=std::chrono::steady_clock::now(); GroupPlanner copy=*this;
 diag_=GroupDiag{};ad_=AltDiag{};diag_first_remembered_=false;diag_fixed_cost_=NAN;
 diag_.active=p_.diag!=0;diag_.real_active=p_.real==1;last_=plan_impl(cs,cd,v,obs);
 if(p_.diag && p_.alt_diag && diag_first_remembered_) {
  copy.p_.alt_diag=0;copy.diag_force_first_=-diag_force_first_;copy.diag_=GroupDiag{};copy.ad_=AltDiag{};
  copy.ad_.dir=copy.diag_force_first_;copy.ad_.run=true;copy.ad_.cmem=diag_fixed_cost_;copy.plan_impl(cs,cd,v,obs);ad_=copy.ad_;
 } diag_force_first_=0;ad_.ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count();return last_;
}
// GroupPlanner::plan_impl 함수 본체는 주성호 담당(7fa67c6에서 plan에서 이름만 옮김)
std::optional<GroupPlan> GroupPlanner::plan_impl(double cs,double cd,double v,const std::vector<Obstacle>& obs) {
 struct Row {double a,b;Obstacle o;int fixed=0;double at=0;bool in_force=true;std::optional<std::pair<double,double>> target[2];int idx=-1;};
 std::vector<Row> rows;
 for(std::size_t k=0;k<obs.size();++k) {const auto& o=obs[k];double a=diff(o.s_start,cs),b=diff(o.s_end,cs);if(b>0 && a<=p_.range){rows.push_back({a,b,o});rows.back().idx=int(k);}}
 mem_.erase(std::remove_if(mem_.begin(),mem_.end(),[&](auto m){return diff(m.s,cs)<=-1;}),mem_.end());
 if(rows.empty()){hold_n_=0;hold_sides_.clear();
  // keep_release: the car centre is past the last obstacle, the rear still beside it, the way back not driven yet:
  // the rest of the last plan with obstacles, measured from the car, until its end (no sides: no obstacle is planned).
  if(p_.keep_release && keep_) {
   const double sh=diff(cs,keep_cs_);const auto& ks=keep_->knots_s;const auto& kd=keep_->knots_d;
   if(sh>=0 && !ks.empty() && sh<ks.back()) {
    GroupPlan g;g.knots_s={0.};g.knots_d={interp(ks,kd,sh)};g.cost=keep_->cost;g.n=0;g.car_s=0;
    for(std::size_t i=0;i<ks.size();++i)if(ks[i]>sh+.05){g.knots_s.push_back(ks[i]-sh);g.knots_d.push_back(kd[i]);}
    if(g.knots_s.size()>=2){roomy_=false;tight_.reset();allow_=std::numeric_limits<double>::infinity();return g;}
   }
   keep_.reset();
  }
  return {};}
 std::stable_sort(rows.begin(),rows.end(),[](auto a,auto b){return a.a<b.a;});
 std::size_t count=1;while(count<rows.size() && rows[count].a-rows[count-1].b<=p_.gap)++count;rows.resize(count);
 bool fixed=false,near=false;
 for(auto& r:rows) {
 auto o=r.o;double sc=.5*(o.s_start+o.s_end),dc=.5*(o.d_lo+o.d_hi);
 for(auto m:mem_)if(std::abs(diff(m.s,sc))<.6 && std::abs(m.d-dc)<.6){r.fixed=m.side;r.at=m.at;}
 fixed|=r.fixed!=0;near|=r.fixed!=0 && r.a<p_.switch_lock;
 double wl=INFINITY,wr=INFINITY;
 for(int j=0;j<5;++j){auto id=index(o.s_start+(o.s_end-o.s_start)*j/4.);wl=std::min(wl,tr_.d_left[id]);wr=std::min(wr,tr_.d_right[id]);}
 const double wl0=wl,wr0=wr;   // exit_hold: the walls beside the box
 // grp_exit_reach 옵션은 장주원 담당
 if(p_.exit_reach) {   // the walls past the box, less the way back the car can make by then (see the option)
  const double hold=p_.rear+p_.exit_ms;   // out beside the box until the rear clears it plus the s margin
  double sp=std::max(v,1.);
  if(p_.exit_reach==2){sp=1.;for(double x=0;x<=hold+p_.release+1e-9;x+=.1)sp=std::max(sp,tr_.vx[index(o.s_end+x)]);}   // the profile speed there
  double el=wl,er=wr;
  for(double x=0;x<=hold+p_.release+1e-9;x+=.1){auto id=index(o.s_end+x);const double y=std::max(x-hold,0.),back=p_.shift_ay*y*y/(pi*pi*sp*sp);
   el=std::min(el,tr_.d_left[id]+back);er=std::min(er,tr_.d_right[id]+back);}
  if(p_.exit_reach!=3){wl=el;wr=er;}
  else {   // only toward a side that keeps the full clearance with its walls past the box
   const double hl=p_.exit_hold>=2 && r.fixed>0?.05:0.,hr=p_.exit_hold>=2 && r.fixed<0?.05:0.;   // exit_hold 2: hysteresis for a held side
   if(o.d_lo+er-2*p_.half_width>=2*p_.c_pref+hl)wl=el;
   if(el-o.d_hi-2*p_.half_width>=2*p_.c_pref+hr)wr=er;
  }
 }
 for(int k=0;k<2;++k) {double free=k==0?wl-o.d_hi-2*p_.half_width:o.d_lo+wr-2*p_.half_width;
 if(free<2*p_.c_min)continue;double c=std::min(p_.c_pref,free/2);
 r.target[k]=std::make_pair(k==0?o.d_hi+p_.half_width+c:o.d_lo-p_.half_width-c,c);
 // grp_keep_line 옵션은 장주원 담당
 // keep_line: a lone obstacle far from the line is cleared on the line itself; do not aim past the line toward it
 if(p_.keep_line && count==1){const double lim=p_.keep_line==2?(k==0?std::min(0.,cd):std::max(0.,cd)):0.;
  r.target[k]->first=k==0?std::max(r.target[k]->first,lim):std::min(r.target[k]->first,lim);}}
 // grp_sliver_w 옵션은 장주원 담당
 if(p_.sliver_w>0 && o.d_hi-o.d_lo<p_.sliver_w) {   // a sliver: each side measured with the box grown towards it
  const double grown[2]={wl-(o.d_lo+p_.sliver_w)-2*p_.half_width,(o.d_hi-p_.sliver_w)+wr-2*p_.half_width};
  for(int k=0;k<2;++k)if(r.target[k] && r.target[1-k] && grown[k]<2*p_.c_min && grown[1-k]>=2*p_.c_min) {
   const double sp=std::max(v,1.),need=std::sqrt(pi*pi*std::abs(r.target[1-k]->first-cd)*sp*sp/p_.shift_ay);
   bool geo=false;   // sliver_geo: the other side within the steering limit (as geo_ok below)
   // grp_sliver_geo 옵션은 장주원 담당
   if(p_.sliver_geo) {
    const double L=std::max(r.a-.3,.2);double km=0;
    for(double x=0;x<=L+1e-9;x+=.1)km=std::max(km,std::abs(tr_.kappa[index(cs+x)]));
    const double kr=pi*pi*std::abs(r.target[1-k]->first-cd)/(2*L*L);geo=kr<=std::max(p_.kappa_hard-km,.05);
    if(geo && p_.sliver_geo==2) {   // the ramp at the profile speed within shift_ay
     double sp=std::max(v,1.);for(double x=0;x<=L+1e-9;x+=.1)sp=std::min(sp,std::max(tr_.vx[index(cs+x)],1.));
     geo=kr*sp*sp<=p_.shift_ay;
    }
   }
   if(need<=std::max(r.a,0.) || geo)r.target[k].reset();
  }
 }
 // grp_commit 옵션은 장주원 담당
 if(p_.commit && r.fixed) {
 // The locked side lost its target this cycle (the box grew). If the other side cannot be reached in the
 // distance left, keep the locked side and aim at the middle of the remaining gap instead of flipping.
 const int k0=r.fixed>0?0:1;
 if(!r.target[k0]) {
 const double other=r.target[1-k0]?r.target[1-k0]->first:(k0==0?o.d_lo-p_.half_width:o.d_hi+p_.half_width);
 const double speed=std::max(v,1.),need=std::sqrt(pi*pi*std::abs(other-cd)*speed*speed/p_.shift_ay);   // at half the shift acceleration
 if(need>std::max(r.a,0.)) {
 double c=.5*(k0==0?wl-o.d_hi-2*p_.half_width:o.d_lo+wr-2*p_.half_width);
 // grp_exit_hold / grp_commit_fit 옵션은 장주원 담당
 // exit_hold: the locked side lost its target to the walls past the box (exit_reach): aim at the walls beside the box
 if(p_.exit_hold && (k0==0?wl<wl0:wr<wr0))c=std::min(p_.c_pref,.5*(k0==0?wl0-o.d_hi-2*p_.half_width:o.d_lo+wr0-2*p_.half_width));
 // commit_fit: only while the car still fits through the remaining gap (c<0: narrower than the car)
 if(!p_.commit_fit || c>=0)r.target[k0]=std::make_pair(k0==0?o.d_hi+p_.half_width+c:o.d_lo-p_.half_width-c,c);
 }
 }
 }
 }
 bool newcomer=false;if(fixed)for(const auto& r:rows)newcomer|=r.fixed==0;
 bool progressed=false;   // the car is already a good part of the way to the nearest locked target
 // grp_switch_prog 옵션은 장주원 담당
 if(p_.switch_prog>0 && rows[0].fixed){const int k0=rows[0].fixed>0?0:1;
 if(rows[0].target[k0]){const double span=rows[0].target[k0]->first-rows[0].at;if(std::abs(span)>.1)progressed=(cd-rows[0].at)/span>=p_.switch_prog;}}
 if(newcomer && p_.new_move>0)for(const auto& r:rows)if(r.fixed && std::abs(cd-r.at)>p_.new_move)newcomer=false;   // already moving to one side: do not flip
 if(!ad_.run && rows[0].fixed){diag_first_remembered_=true;diag_force_first_=rows[0].fixed;}
 alt_[0]=alt_[1]=1e300;bool force_on=p_.force_side!=0;
 bool relax=false;   // true only while rebuilding a locked combination that failed the curvature limit
 bool nozig=false;   // true only during the no_zigzag re-choice: combinations with a zigzag are skipped
 bool geo_on=p_.reach_geo>=2;   // reach_geo 2: first ramps beyond the steering limit are skipped (off again if none is left)
 bool geo_all=false,geo_fell=false;   // reach_geo 3: held rows checked too; the last search fell back to no check
 double look=0;   // >0 only during the newcomer re-choice: wall clearance also looks this far ahead
 auto zig_combo=[&](const std::vector<int>& c) {   // the zigzag test below; no_zigzag 2 over the search ramp (0.3 m off each box)
  for(std::size_t i=0;i+1<count && i+1<c.size();++i)if(c[i]!=c[i+1]){
   if(p_.no_zigzag>=3) {   // the body crosses from one side of box i to the other side of box i+1
    const auto sl=[&](const auto& o){return p_.sliver_w>0 && o.d_hi-o.d_lo<p_.sliver_w;};   // a sliver may reach sliver_w toward the side passed
    const auto lo=[&](const auto& o){return sl(o)?std::min(o.d_lo,o.d_hi-p_.sliver_w):o.d_lo;};
    const auto hi=[&](const auto& o){return sl(o)?std::max(o.d_hi,o.d_lo+p_.sliver_w):o.d_hi;};
    const auto& o0=rows[i].o;const auto& o1=rows[i+1].o;
    const double m=p_.no_zigzag==4?p_.c_min:0.;   // 4: the search keeps c_min from each box
    const double need=(c[i]<0?(hi(o1)+p_.half_width)-(lo(o0)-p_.half_width):(hi(o0)+p_.half_width)-(lo(o1)-p_.half_width))+2*m;
    const double R=1/p_.kappa_hard,g=std::max(rows[i+1].a-rows[i].b,0.);
    if(need>0 && g<2*R && need>2*R*(1-std::cos(std::asin(g/(2*R)))))return true;
    continue;}
   const auto& t0=rows[i].target[c[i]>0?0:1];const auto& t1=rows[i+1].target[c[i+1]>0?0:1];
   const double gap=std::max(rows[i+1].a-rows[i].b-(p_.no_zigzag==2?.6:0.),.2);
   if(t0 && t1 && pi*pi*std::abs(t1->first-t0->first)/(2*gap*gap)>p_.kappa_hard)return true;}
  return false;};
 auto corridor=[&](std::size_t j,const std::vector<int>& c) {   // between: boxes j, j+1 passed on the two sides of the gap between them, body spans both
  if(!p_.between || j+1>=count || j+1>=c.size() || c[j]==c[j+1])return false;
  const auto& up=c[j]>0?rows[j].o:rows[j+1].o;const auto& dn=c[j]>0?rows[j+1].o:rows[j].o;   // up: passed above (+1), dn: passed below (-1)
  return up.d_hi<dn.d_lo && rows[j+1].a-rows[j].b<p_.front+p_.rear;};
 // grp_reach_geo 옵션은 장주원 담당
 auto geo_ok=[&](double target,double a) {   // reach_geo: the ramp to target, ending 0.3 m before the box, within the steering limit
  const double L=std::max(a-.3,.2);double km=0;
  for(double x=0;x<=L+1e-9;x+=.1)km=std::max(km,std::abs(tr_.kappa[index(cs+x)]));
  return pi*pi*std::abs(target-cd)/(2*L*L)<=std::max(p_.kappa_hard-km,.05);};
 std::vector<GroupPlan>* pool=nullptr;   // geo_grade: every complete candidate of a search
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
 double speed=std::max(v,1.),obs_short=0;   // obs_short: summed per-obstacle clearance shortfall (cl_each)
 double first_dd=NAN,first_L=NAN,first_ks=NAN;int first_reach=-1;
 Array run_targets;std::vector<std::size_t> run_lengths;std::vector<bool> mid(count,false);
 // grp_merge_stage 옵션은 장주원 담당
 std::vector<std::size_t> stage_to(count);for(std::size_t j=0;j<count;++j)stage_to[j]=j;   // merge_stage: the box that sets the run target
 std::vector<double> staged_d(count,std::numeric_limits<double>::quiet_NaN());   // merge_stage: the least d past the box along the staged ramp
 std::vector<std::tuple<double,double,double>> achieved_shifts;double last_shift=0;
 // grp_merge 옵션은 장주원 담당
 if(p_.merge) {
 run_targets.resize(count);run_lengths.resize(count);
 for(std::size_t begin=0;begin<count;) {
 std::size_t end=begin+1;while(end<count && combo[end]==combo[begin])++end;
 double target=rows[begin].target[combo[begin]==1?0:1]->first;
 for(std::size_t j=begin+1;j<end;++j) {
 double t=rows[j].target[combo[j]==1?0:1]->first;
 target=combo[begin]>0?std::max(target,t):std::min(target,t);
 }
 for(std::size_t j=begin;j<end;++j){run_targets[j]=target;run_lengths[j]=end-begin;
 // grp_merge_cap 옵션은 장주원 담당
 if(p_.merge_cap){const auto& own=*rows[j].target[combo[j]==1?0:1];   // narrow gap: its own target is the middle, do not go past it
 if(own.second<p_.c_pref-1e-9)run_targets[j]=own.first;}}
 if(p_.merge_stage){std::size_t bind=begin;for(std::size_t j=begin;j<end;++j)if(rows[j].target[combo[j]==1?0:1]->first==target){bind=j;break;}stage_to[begin]=bind;}
 begin=end;
 }
 // grp_between / grp_between_fit 옵션은 장주원 담당
 if(p_.between)for(std::size_t j=0;j+1<count;++j)if(corridor(j,combo)) {
  const auto& up=combo[j]>0?rows[j].o:rows[j+1].o;const auto& dn=combo[j]>0?rows[j+1].o:rows[j].o;
  const double m=.5*(up.d_hi+dn.d_lo);   // the middle of the gap: equal clearance to both boxes
  if(p_.between_fit) {   // the middle of the range every box of both runs leaves the car centre
   double lo=-INFINITY,hi=INFINITY;
   auto add=[&](std::size_t q){const auto& o=rows[q].o;if(combo[q]>0)lo=std::max(lo,o.d_hi+p_.half_width+p_.c_min);else hi=std::min(hi,o.d_lo-p_.half_width-p_.c_min);};
   for(std::size_t q=j+1;q-->0 && combo[q]==combo[j];)add(q);
   for(std::size_t q=j+1;q<count && combo[q]==combo[j+1];++q)add(q);
   if(lo<=hi) {
    const double mf=.5*(lo+hi);
    for(std::size_t q=j+1;q-->0 && combo[q]==combo[j];){run_targets[q]=mf;mid[q]=true;}
    for(std::size_t q=j+1;q<count && combo[q]==combo[j+1];++q){run_targets[q]=mf;mid[q]=true;}
   } else {run_targets[j]=m;run_targets[j+1]=m;mid[j]=mid[j+1]=true;}
   continue;
  }
  for(std::size_t q=j+1;q-->0 && combo[q]==combo[j];){run_targets[q]=m;mid[q]=true;}
  for(std::size_t q=j+1;q<count && combo[q]==combo[j+1];++q){run_targets[q]=m;mid[q]=true;}
 }
 }
 for(std::size_t i=0;i<count;++i) {
 auto r=rows[i];auto tc=*r.target[combo[i]==1?0:1];double dt=tc.first,c=tc.second;
 double own_target=dt;
 if(p_.merge)dt=run_targets[i];
 if(!p_.merge){if(p_.diag && c<minc)minc_s=.5*(r.o.s_start+r.o.s_end);minc=std::min(minc,c);}
 double ka=std::max(r.a-.3,ps+.2),kb=r.b+.3,dd=dt-pd,start=ps,viol=0;
 std::size_t stage_b=i;const double ka0=ka,kb0=kb;
 // grp_merge_stage 옵션은 장주원 담당
 if(p_.merge && p_.merge_stage && p_.clip!=1 && p_.clip!=2 && stage_to[i]>i && !mid[i]) {
  bool same=true;for(std::size_t j=i+1;j<=stage_to[i];++j)same=same && !mid[j] && run_targets[j]==run_targets[i];
  if(same){stage_b=stage_to[i];ka=std::max(rows[stage_b].a-.3,ps+.2);kb=std::max(kb,ka+.2);}
 }
 auto stage_clears=[&]{   // every box before the one that sets the target keeps its own target along the ramp
  for(std::size_t j=i;j<stage_b;++j) {
   const double own=rows[j].target[combo[j]==1?0:1]->first;double least=combo[j]>0?INFINITY:-INFINITY;
   for(double x=rows[j].a;x<=rows[j].b+1e-9;x+=.05) {
    const double w=std::clamp((x-start)/std::max(ka-start,1e-6),0.,1.),d=pd+dd*.5*(1-std::cos(pi*w));
    least=combo[j]>0?std::min(least,d):std::max(least,d);
   }
   if(combo[j]>0?least<own-1e-9:least>own+1e-9)return false;
   staged_d[j]=least;
  }
  return true;
 };
 auto stage_undo=[&]{for(std::size_t j=i;j<stage_b;++j)staged_d[j]=std::numeric_limits<double>::quiet_NaN();ka=ka0;kb=kb0;stage_b=i;};
 if(p_.clip==3 || p_.clip==4) {
 // grp_clip 3·4 옵션은 장주원 담당
 // clip=3: only move the ramp start past a wall that the ramp from the car would cut (earliest wall-free start).
 // Targets, costs and candidate rejection stay as with clip=0; the sharper ramp is priced by the existing curvature penalty.
 // clip=4: as 3, but only the wall the ramp moves toward counts. A wall the car is already close to and moves away from
 // is not cut by the ramp, and a later start would only keep the car next to it for longer.
 auto cut=[&](double x0) {
  if(p_.clip==3)return ramp(cs,ps,pd,ka,dt,x0);
  if(dt==pd)return 0.;
  double over=0;
  for(std::size_t j=0;;++j) {
   double x=ps+j*.1;if(x>=ka+1e-9) break;
   if(x<x0-1e-9) continue;
   double f=std::clamp((x-x0)/std::max(ka-x0,1e-6),0.,1.);
   double d=pd+(dt-pd)*.5*(1-std::cos(pi*f)); auto lim=limits(cs+x);
   over=std::max(over,dt>pd?d-lim.second:lim.first-d);
  } return over;
 };
 auto clip_start=[&]{start=ps;if(cut(ps)>1e-9)for(double x=ps+.25;x<=ka-.05;x+=.25)if(cut(x)<=1e-9){start=x;break;}};
 clip_start();
 if(stage_b>i && !stage_clears()){stage_undo();clip_start();}
 } else if(p_.clip) {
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
 if(p_.clip==0 && stage_b>i && !stage_clears())stage_undo();
 if(p_.merge) {
 if(run_lengths[i]>1 || mid[i])c+=combo[i]*((std::isnan(staged_d[i])?dt:staged_d[i])-own_target);
 if(p_.diag && c<minc)minc_s=.5*(r.o.s_start+r.o.s_end);minc=std::min(minc,c);
 }
 if(p_.cl_each)obs_short+=std::max(p_.cl_thr-c,0.);
 double ds=std::max(ka-start,.2),ks=pi*pi*std::abs(dd)/(2*ds*ds),k=tr_.kappa[index(.5*(r.o.s_start+r.o.s_end))];
 double ke=1-k*dt<.1?INFINITY:std::abs(k/(1-k*dt));if(ke>(p_.kappa_soft?p_.kappa_hard:p_.kappa_max) && !relax){if(p_.diag)++diag_.search[si][combo[0]==1?0:1].curvature;return;}
 if(geo_on && i==0 && (geo_all || (!r.fixed && p_.reach_geo<5))) {   // reach_geo 5: only the held-choice replacement checks   // reach_geo 2: the first ramp toward a new obstacle needs no curvature past the steering limit
  double over=0;   // beyond both kappa_hard and what following the offset alone needs, sampled along the ramp
  for(double x=start;x<=ka+1e-9;x+=.1) {
   const double w=std::clamp((x-start)/ds,0.,1.),cw=std::cos(pi*w),d=pd+dd*.5*(1-cw),road=tr_.kappa[index(cs+x)];
   if(1-road*d<.1)continue;
   const double eff=road/(1-road*d);
   over=std::max(over,std::abs(eff+dd*pi*pi/(2*ds*ds)*cw)-std::max(std::abs(eff),p_.kappa_hard));
  }
  if(over>1e-9){if(p_.diag)++diag_.search[si][combo[0]==1?0:1].curvature;return;}
 }
 double pen=std::max(speed*speed*ks/p_.shift_ay-1,0.)+std::max(ks/p_.kappa_max-1,0.)+std::max((ke+ks)/p_.kappa_hard-1,0.);
 // grp_ramp_k 옵션은 장주원 담당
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
 if(p_.kappa_soft && ke>p_.kappa_max)pen+=ke/p_.kappa_max-1;   // tighter than preferred but still drivable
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
 } else if(p_.clearance){double mc=minc,mw=INFINITY;const double cl_end=std::max(ps,.1)+(p_.cl_release?p_.release:0.);for(std::size_t i=0;i*.1<cl_end;++i){double s=i*.1,d=interp(out.knots_s,out.knots_d,s)*(1.+p_.os);auto l=limits(cs+s);if(look>0){auto f=limits(cs+s+look);l.first=std::max(l.first,f.first);l.second=std::min(l.second,f.second);}double next=std::min({mc,l.second+p_.clip_margin-d,d-l.first+p_.clip_margin});if(p_.diag && next<mc)diag_ms=cs+s;mc=next;mw=std::min({mw,l.second+p_.clip_margin-d,d-l.first+p_.clip_margin});}diag_mc=mc;double thr=p_.cl_thr;
 if(p_.tight_thr>0 && count>=2) {
 // A tight wall is accepted (down to tight_thr) only for a same-side run the car does not have to cross into.
 bool same=true;for(std::size_t i=1;i<count;++i)same&=combo[i]==combo[0];
 const double c0=.5*(rows[0].o.d_lo+rows[0].o.d_hi);
 // grp_tight_body / grp_tight_all 옵션은 장주원 담당
 // tight_body: "already on that side" means the car body is clear of the first obstacle on that side, not only its centre
 const bool tb_clear=combo[0]>0?cd-p_.half_width>=rows[0].o.d_hi:cd+p_.half_width<=rows[0].o.d_lo;
 // tight_all: the car body is on that side of every obstacle of the run, not only of the first
 bool all_clear=true;
 if(p_.tight_all)for(std::size_t i=0;i<count;++i)all_clear&=combo[0]>0?cd-p_.half_width>=rows[i].o.d_hi:cd+p_.half_width<=rows[i].o.d_lo;
 if(same && combo[0]*(cd-c0)>0 && (!p_.tight_body || tb_clear) && all_clear)thr=std::min(thr,p_.tight_thr);
 }
 diag_cl=p_.cl_each?p_.cl_w*(obs_short+std::max(thr-mw,0.)):p_.cl_w*std::max(thr-mc,0.);out.cost+=diag_cl;}
 if(p_.diag){auto& q=diag_.search[si][combo[0]==1?0:1];++q.complete;if(out.cost<q.cost){q.cost=out.cost;q.clearance_cost=diag_cl;q.min_clearance=diag_mc;q.min_s=diag_ms;q.real_clearance=real_mc;q.err_margin=err;q.release_clearance=release_mc;q.body_clearance=body_extra;q.directional_error=error_extra;q.corridor_width=width_extra;q.applied_error=error_extra;q.error_capped=capped_extra;}}
 if(ad_.run && (!best || out.cost<best->cost)){ad_.complete=true;ad_.cost=out.cost;ad_.cl_cost=diag_cl;ad_.min_clear=diag_mc;ad_.min_s=diag_ms;ad_.dd=first_dd;ad_.L=first_L;ad_.kshift=first_ks;ad_.reach=first_reach;}
 if(pool)pool->push_back(out);
 if(nozig && zig_combo(combo))return;
 if(!best || out.cost<best->cost)best=out;
 {int fk=combo[0]==1?0:1;alt_[fk]=std::min(alt_[fk],out.cost);}
 };visit(0);if(!best && force_on){force_on=false;visit(0);force_on=true;}
 if(!best && geo_on){geo_on=false;geo_fell=true;visit(0);geo_on=true;}   // nothing within the steering limit: as before
 return best;
 };
 if(ad_.run){search(false);return {};}
 auto best=search(true);if(best)diag_fixed_cost_=best->cost;
 if(!best && p_.commit>1 && fixed && (near || p_.commit>=3)) {
 // grp_switch_reach / grp_reach_geo 옵션은 장주원 담당
 // The locked combination only fails the curvature limit. If the free choice would change a side that
 // can no longer be reached, rebuild the locked combination without that limit and keep it.
 relax=true;auto held=search(true);relax=false;
 if(held) {
 auto free=search(false);bool out=!free;
 if(free)for(std::size_t i=0;i<count;++i)if(rows[i].fixed && free->sides[i]!=rows[i].fixed) {
 const auto& t=rows[i].target[free->sides[i]>0?0:1];const double sp=std::max(v,1.);
 if(!t || std::sqrt(pi*pi*std::abs(t->first-cd)*sp*sp/p_.shift_ay)>std::max(rows[i].a,0.))out=true;}
 if(out)best=held;
 }
 }
 if(!best || (p_.switching && fixed && (!near || std::isfinite(p_.lock_override)))){auto free=search(false);double margin=near?p_.lock_override:p_.switch_margin;bool tighter=false;
 // grp_roomy_margin / grp_switch_prog 옵션은 장주원 담당
 if(p_.roomy_margin>0 && best && !near){   // every locked obstacle keeps its preferred clearance: switch only for a clear gain
 bool roomy=true;for(std::size_t i=0;i<count;++i)if(rows[i].fixed){const auto& t=rows[i].target[rows[i].fixed>0?0:1];if(!t || t->second<p_.c_pref-1e-6)roomy=false;}
 if(roomy)margin=std::max(margin,p_.roomy_margin);}
   // halfway to a roomy side: do not leave it for a tighter one because of something farther away
 if(best && free && progressed && !near && free->sides[0]!=rows[0].fixed){const int kn=free->sides[0]>0?0:1;
 tighter=rows[0].target[kn] && rows[0].target[1-kn] && rows[0].target[kn]->second<rows[0].target[1-kn]->second;}
 bool win=best && free && !tighter && free->cost+margin<best->cost;
 const bool win_cost=win;
 // grp_reach_grade 옵션은 장주원 담당
 auto reach_ratio=[&](const GroupPlan& g) {   // reach_grade: the worst shift, needed length over the length it has
  const double sp=std::max(v,1.);double rr=0;
  for(std::size_t i=0;i+2<g.knots_s.size();++i) {
   const double dd=std::abs(g.knots_d[i+1]-g.knots_d[i]);if(dd<1e-9)continue;
   const double L=std::max(g.knots_s[i+1]-g.knots_s[i],.05);
   rr=std::max(rr,std::sqrt(pi*pi*dd*sp*sp/(2*p_.shift_ay))/L);
  }
  return rr;};
 if(p_.switch_reach && win) {   // st31: a far switch must also be reachable (see the option)
  const double sp=std::max(v,1.);
  for(std::size_t i=0;i<count && win;++i)if(rows[i].fixed && free->sides[i]!=rows[i].fixed) {
   const auto& f=rows[i].target[free->sides[i]>0?0:1];
   if(!f || std::sqrt(pi*pi*std::abs(f->first-cd)*sp*sp/(2*p_.shift_ay))>std::max(rows[i].a,0.) || (p_.reach_geo && !geo_ok(f->first,rows[i].a)))win=false;
  }
 }
 if(p_.reach_grade>0 && p_.switch_reach && win_cost && !win && reach_ratio(*free)<reach_ratio(*best)*(1-p_.reach_grade))win=true;
 // grp_switch_hold 옵션은 장주원 담당
 if(p_.switch_hold>1){   // a far switch must win this many cycles in a row, unless it only moves to more room (a blocked held side does not wait)
 bool roomier=false,tighter_any=false;   // roomier: no changed obstacle loses clearance and at least one gains
 if(win)for(std::size_t i=0;i<count;++i)if(free->sides[i]!=best->sides[i]){const auto& f=rows[i].target[free->sides[i]>0?0:1];const auto& h=rows[i].target[best->sides[i]>0?0:1];
 if(!f || !h || f->second<h->second-1e-3)tighter_any=true;else if(f->second>h->second+1e-3)roomier=true;}
 roomier=roomier && !tighter_any;
 if(win && !roomier){
 if(free->sides==hold_sides_)++hold_n_;else{hold_sides_=free->sides;hold_n_=1;}
 if(hold_n_<p_.switch_hold)win=false;else{hold_n_=0;hold_sides_.clear();}
 } else {hold_n_=0;hold_sides_.clear();}
 }
 if(!best || win)best=free;}
 else if(p_.new_margin>0 && fixed && near && newcomer){
 // grp_new_margin / grp_new_front / grp_new_move 옵션은 장주원 담당
 // A newcomer joined a locked group: compare the locked and the free combination on the same basis (wall ahead included).
 look=p_.new_front;
 auto held=look>0?search(true):best;auto free=search(false);look=0;
 if(free && (!held || free->cost+p_.new_margin<held->cost))best=free;}
 // grp_lock_break 옵션은 장주원 담당
 // lock_break: the lock stops dithering between comparable combinations; a held one that turned into a zigzag
 // (soft curvature only penalises it) is dropped even inside the lock distance for a cheaper free choice without one
 auto zigzag=[&](const GroupPlan& g) {   // a side change between neighbouring boxes sharper than the car can steer at any speed
  for(std::size_t i=0;i+1<count && i+1<g.sides.size();++i)if(g.sides[i]!=g.sides[i+1]){
   if(corridor(i,g.sides))continue;   // between: one target for the pair, no shift between them
   const auto& t0=rows[i].target[g.sides[i]>0?0:1];const auto& t1=rows[i+1].target[g.sides[i+1]>0?0:1];
   const double gap=std::max(rows[i+1].a-rows[i].b,.2);   // the shift curvature of the search (ks), floor 0.2 m as there
   if(t0 && t1 && pi*pi*std::abs(t1->first-t0->first)/(2*gap*gap)>p_.kappa_hard)return true;}
  return false;};
 if(p_.lock_break>0 && best && fixed && near && zigzag(*best)){auto free=search(false);if(free && !zigzag(*free) && free->cost+p_.lock_break<best->cost)best=free;}
 // grp_lock_roomier 옵션은 장주원 담당
 // lock_roomier: the lock keeps the first choice, often made on the first look at an obstacle. A cheaper free choice still
 // replaces it inside the lock distance when it only moves towards room (no changed obstacle loses clearance, one gains),
 // every new side can be reached in the distance left and it is no zigzag. One-way, so the two cannot alternate.
 if(p_.lock_roomier && best && fixed && near) {
  auto free=search(false);
  if(free && free->sides!=best->sides && free->cost<best->cost && !zigzag(*free)) {
   bool ok=true,roomier=false;const double sp=std::max(v,1.);
   for(std::size_t i=0;i<count && ok;++i)if(free->sides[i]!=best->sides[i]) {
    const auto& f=rows[i].target[free->sides[i]>0?0:1];const auto& h=rows[i].target[best->sides[i]>0?0:1];
    if(!f || (h && f->second<h->second-1e-3) || std::sqrt(pi*pi*std::abs(f->first-cd)*sp*sp/(2*p_.shift_ay))>std::max(rows[i].a,0.) || (p_.reach_geo && !geo_ok(f->first,rows[i].a)))ok=false;   // the same shift-acceleration limit as the search
    else if(!h || f->second>h->second+1e-3)roomier=true;
   }
   if(ok && roomier)best=free;
  }
 }
 // grp_no_zigzag 옵션은 장주원 담당
 // no_zigzag: a zigzag cannot be driven at any speed; the cheapest combination without one replaces it, held or not,
 // when every changed side can be reached in the distance left (the shift-acceleration limit of lock_roomier)
 if(p_.no_zigzag && best && zig_combo(best->sides)) {
  nozig=true;auto alt=search(false);nozig=false;
  if(alt) {
   bool ok=true;const double sp=std::max(v,1.);
   for(std::size_t i=0;i<count && ok;++i)if(alt->sides[i]!=best->sides[i]) {
    const auto& f=rows[i].target[alt->sides[i]>0?0:1];
    if(!f || std::sqrt(pi*pi*std::abs(f->first-cd)*sp*sp/(2*p_.shift_ay))>std::max(rows[i].a,0.) || (p_.reach_geo && !geo_ok(f->first,rows[i].a)))ok=false;
   }
   if(ok)best=alt;
  }
 }
 // grp_reach_geo / grp_geo_grade 옵션은 장주원 담당
 // reach_geo 3: a held first ramp beyond the steering limit gives way to a free choice within it (none: it stays)
 auto first_over=[&](const GroupPlan& g) {   // the curvature the first ramp toward rows[0] needs past the limit (fx90 test)
  std::size_t j=1;while(j<g.knots_s.size() && std::abs(g.knots_d[j]-g.knots_d[0])<1e-9)++j;
  if(j>=g.knots_s.size() || count==0 || g.knots_s[j]>rows[0].a+1e-6)return 0.;
  const double x0=g.knots_s[j-1],x1=g.knots_s[j],d0=g.knots_d[j-1],dd0=g.knots_d[j]-d0,L=std::max(x1-x0,.2);double over=0;
  for(double x=x0;x<=x1+1e-9;x+=.1) {
   const double w=std::clamp((x-x0)/L,0.,1.),cw=std::cos(pi*w),d=d0+dd0*.5*(1-cw),road=tr_.kappa[index(cs+x)];
   if(1-road*d<.1)continue;
   const double eff=road/(1-road*d);
   over=std::max(over,std::abs(eff+dd0*pi*pi/(2*L*L)*cw)-std::max(std::abs(eff),p_.kappa_hard));
  }
  return over;};
 auto plan_over=[&](const GroupPlan& g) {   // geo_grade: first_over over every shift of the plan but the way back
  double over=0;
  for(std::size_t i=0;i+2<g.knots_s.size();++i) {
   const double x0=g.knots_s[i],x1=g.knots_s[i+1],d0=g.knots_d[i],dd0=g.knots_d[i+1]-d0;if(std::abs(dd0)<1e-9)continue;
   const double L=std::max(x1-x0,.2);
   for(double x=x0;x<=x1+1e-9;x+=.1) {
    const double w=std::clamp((x-x0)/L,0.,1.),cw=std::cos(pi*w),d=d0+dd0*.5*(1-cw),road=tr_.kappa[index(cs+x)];
    if(1-road*d<.1)continue;
    const double eff=road/(1-road*d);
    over=std::max(over,std::abs(eff+dd0*pi*pi/(2*L*L)*cw)-std::max(std::abs(eff),p_.kappa_hard));
   }
  }
  return over;};
 if(p_.geo_grade>0 && p_.reach_geo>=3 && best && fixed && first_over(*best)>1e-9) {
  std::vector<GroupPlan> all;pool=&all;search(false);pool=nullptr;
  const double ob=plan_over(*best);int pick=-1;double po=INFINITY;bool within=false;
  for(std::size_t k=0;k<all.size();++k) {
   const auto& g=all[k];if(g.sides==best->sides || (p_.no_zigzag && zig_combo(g.sides)))continue;
   bool tighter=false;   // reach_geo 4: a changed obstacle loses target clearance
   if(p_.reach_geo>=4)for(std::size_t i=0;i<count && i<g.sides.size() && i<best->sides.size();++i)if(g.sides[i]!=best->sides[i]) {
    const auto& f=rows[i].target[g.sides[i]>0?0:1];const auto& h=rows[i].target[best->sides[i]>0?0:1];
    if(!f || (h && f->second<h->second-1e-3))tighter=true;}
   if(tighter)continue;
   const double o=plan_over(g);const bool in=o<=1e-9;
   if(in && (!within || g.cost<all[pick].cost)){pick=int(k);po=o;within=true;}
   else if(!within && (o<po-1e-9 || (std::abs(o-po)<=1e-9 && g.cost<all[pick].cost))){pick=int(k);po=o;}
  }
  if(pick>=0 && (within || (po<ob*(1-p_.geo_grade) && po<=p_.kappa_hard)))best=all[pick];
  // geo_grade end
 } else if(p_.reach_geo>=3 && best && fixed && first_over(*best)>1e-9) {
  geo_all=true;geo_fell=false;auto alt=search(false);geo_all=false;
  bool tighter=false;   // reach_geo 4: a changed obstacle loses target clearance
  if(alt && p_.reach_geo>=4)for(std::size_t i=0;i<count && i<alt->sides.size() && i<best->sides.size();++i)if(alt->sides[i]!=best->sides[i]) {
   const auto& f=rows[i].target[alt->sides[i]>0?0:1];const auto& h=rows[i].target[best->sides[i]>0?0:1];
   if(!f || (h && f->second<h->second-1e-3))tighter=true;}
  if(alt && !geo_fell && !tighter && alt->sides!=best->sides && !(p_.no_zigzag && zig_combo(alt->sides)))best=alt;
 }
 roomy_=false;
 if(!best){keep_.reset();return {};}
 roomy_=true;for(std::size_t i=0;i<count;++i){const auto& t=rows[i].target[best->sides[i]>0?0:1];if(!t || t->second<p_.c_pref-1e-6)roomy_=false;}
 tight_.reset();   // the first obstacle whose chosen side is tight: where it is, its gap target and clearance
 for(std::size_t i=0;i<count && !tight_;++i){const auto& t=rows[i].target[best->sides[i]>0?0:1];if(t && t->second<p_.c_pref-1e-6)tight_=std::array<double,3>{rows[i].a,t->first,t->second};}
 allow_=std::numeric_limits<double>::infinity();
 for(std::size_t i=0;i+2<best->knots_s.size();++i) {   // every shift towards an obstacle target (not the way back to the line)
 if(i==0 && best->sides[0]*(best->knots_d[1]-best->knots_d[0])<=0)continue;   // already further out than the first target: nothing urgent
 const double dd=std::abs(best->knots_d[i+1]-best->knots_d[i])-.1;if(dd<=0)continue;   // 0.1 m of slack: small offsets beside an obstacle are not a shift
 const double ds=std::max(best->knots_s[i+1]-best->knots_s[i],.2),vi2=p_.shift_ay*2*ds*ds/(pi*pi*dd);
 allow_=std::min(allow_,std::sqrt(vi2+2*p_.allow_dec*std::max(best->knots_s[i],0.)));
 }
 for(std::size_t i=0;i<count;++i){auto o=rows[i].o;double s=.5*(o.s_start+o.s_end),d=.5*(o.d_lo+o.d_hi);bool hit=false;
 for(auto& m:mem_)if(std::abs(diff(m.s,s))<.6 && std::abs(m.d-d)<.6){m={s,d,best->sides[i],m.side==best->sides[i]?m.at:cd};hit=true;}
 if(!hit)mem_.push_back({s,d,best->sides[i],cd});}
 best->obs_idx.clear();for(std::size_t i=0;i<count;++i)best->obs_idx.push_back(rows[i].idx);   // the obstacle of each side
 if(p_.keep_release){keep_=best;keep_cs_=cs;}
 return best;
}
}
