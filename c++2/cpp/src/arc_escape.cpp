#include "arc_escape.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
// arc_escape 구현과 내부 도우미 함수는 장주원 담당
namespace mppi_racer::b {
namespace {
struct Box { double s0,s1,d0,d1; };   // relative to the start s
struct Pose { double rs=0,d=0,h=0,k=0; };
struct Ctx {
 const TrackGeometry& tr;const ArcEscapeOptions& o;double s0;std::vector<Box> boxes;double goal=0;
 int index(double s) const {
  const auto& t=tr.data();double m=std::fmod(s,t.length);if(m<0)m+=t.length;
  int i=int(std::floor(m/t.spacing));return ((i%t.n)+t.n)%t.n;
 }
 // body to boxes (separating-axis gap, a lower bound of the distance) and corners to walls
 double clearance(double rs,double d,double h) const {
  const double c=std::cos(h),sn=std::sin(h),hl=.5*(o.front+o.rear),off=.5*(o.front-o.rear);
  const double cx=rs+off*c,cy=d+off*sn;
  double best=std::numeric_limits<double>::infinity();
  for(const auto& b:boxes) {
   const double bx=.5*(b.s0+b.s1),by=.5*(b.d0+b.d1),ex=.5*(b.s1-b.s0),ey=.5*(b.d1-b.d0);
   const double ax[4][2]={{1,0},{0,1},{c,sn},{-sn,c}};double gap=-std::numeric_limits<double>::infinity();
   for(const auto& a:ax) {
    const double ra=hl*std::abs(c*a[0]+sn*a[1])+o.half_width*std::abs(-sn*a[0]+c*a[1]);
    const double rb=ex*std::abs(a[0])+ey*std::abs(a[1]);
    gap=std::max(gap,std::abs((cx-bx)*a[0]+(cy-by)*a[1])-ra-rb);
   }
   best=std::min(best,gap);
  }
  const auto& t=tr.data();
  for(double lx:{o.front,-o.rear})for(double ly:{o.half_width,-o.half_width}) {
   const double ps=rs+lx*c-ly*sn,pd=d+lx*sn+ly*c;const int i=index(s0+ps);
   best=std::min(best,std::min(t.d_left[i]-pd,pd+t.d_right[i]));
  }
  return best;
 }
 double clearance(const Pose& p) const { return clearance(p.rs,p.d,p.h); }
 // one step of length ds toward curvature k (the wheels turn at most krate per metre) in Frenet terms
 void advance(Pose& p,double k) const {
  if(o.krate>0){const double dk=o.krate*o.step;p.k=std::clamp(k,p.k-dk,p.k+dk);} else p.k=k;
  const double kr=tr.data().kappa[index(s0+p.rs)],den=std::max(1.-kr*p.d,.2),ds=o.step;
  p.rs+=ds*std::cos(p.h)/den;p.d+=ds*std::sin(p.h);p.h+=ds*(p.k-kr*std::cos(p.h)/den);
 }
 double score(double clear,double k1) const {
  if(o.cap<=0)return clear;
  return std::min(clear,o.margin+o.cap)-(std::isfinite(o.k1_pref)?o.pref_w*std::abs(k1-o.k1_pref):0.);
 }
 // two arcs from p; the best by score (or the first found)
 std::optional<ArcEscape> search(Pose p0) const {
  std::optional<ArcEscape> best;double best_score=-std::numeric_limits<double>::infinity();
  const int n=std::max(o.kappas,2);
  const double start=clearance(p0);
  if(start<o.margin)return std::nullopt;                           // already touching: nothing to plan from
  auto take=[&](double k1,double l1,double k2,double w){
   const double sc=score(w,k1);if(!best||sc>best_score){best=ArcEscape{k1,l1,k2,w,goal};best_score=sc;}
  };
  for(int i=0;i<n;++i) {
   const double k1=-o.kappa_max+2*o.kappa_max*i/(n-1);
   Pose p=p0;double worst=start;
   for(int a=1;a*o.step<=o.first_max+1e-9;++a) {
    advance(p,k1);worst=std::min(worst,clearance(p));
    if(worst<o.margin)break;
    if(best && score(worst,k1)<=best_score)break;                   // only gets worse from here
    if(p.rs>=goal && std::abs(p.h)<=o.heading_max){take(k1,a*o.step,k1,worst);if(o.first_only)return best;break;}
    if(a%2)continue;                                                 // the second arc starts every 0.1 m
    for(int j=0;j<n;++j) {
     const double k2=-o.kappa_max+2*o.kappa_max*j/(n-1);
     Pose q=p;double w2=worst;
     for(int b=1;b*o.step<=o.second_max+1e-9;++b) {
      advance(q,k2);w2=std::min(w2,clearance(q));
      if(w2<o.margin || (best && score(w2,k1)<=best_score))break;
      if(q.rs>=goal){if(std::abs(q.h)<=o.heading_max){take(k1,a*o.step,k2,w2);if(o.first_only)return best;}break;}
     }
    }
   }
  }
  return best;
 }
};
Ctx context(const TrackGeometry& tr,double s,double d,const std::vector<Obstacle>& obs,const ArcEscapeOptions& o) {
 Ctx x{tr,o,s,{},0};
 for(const auto& ob:obs) {
  const double a=tr.s_diff(ob.s_start,s);if(a<-o.behind||a>o.look)continue;
  Box b{a,a+std::max(tr.s_diff(ob.s_end,ob.s_start),0.),ob.d_lo,ob.d_hi};
  if(b.s1-b.s0<o.min_box)b.s1=b.s0+o.min_box;                     // a partly seen box goes on beyond its far end
  if(b.d1-b.d0<o.min_box){if(d>.5*(b.d0+b.d1))b.d0=b.d1-o.min_box;else b.d1=b.d0+o.min_box;}   // and away from the car
  x.boxes.push_back(b);
  if(b.s1>0)x.goal=std::max(x.goal,b.s1+o.goal_extra);
 }
 if(o.goal_link>0 && x.goal>0) {                                   // only as far as the first group of boxes ahead
  std::vector<Box> ahead;for(const auto& b:x.boxes)if(b.s1>0)ahead.push_back(b);
  std::sort(ahead.begin(),ahead.end(),[](const Box& a,const Box& b){return a.s0<b.s0;});
  double end=ahead[0].s1;
  for(size_t i=1;i<ahead.size() && ahead[i].s0<=end+o.goal_link;++i)end=std::max(end,ahead[i].s1);
  x.goal=end+o.goal_extra;
 }
 return x;
}
Pose start_pose(double d,double heading,const ArcEscapeOptions& o,double k_first) {
 Pose p;p.d=d;p.h=heading;p.k=std::isfinite(o.kappa0)?std::clamp(o.kappa0,-o.kappa_max,o.kappa_max):k_first;return p;
}
}
double arc_escape_clearance(const TrackGeometry& tr,double s0,double d0,double s,double d,double heading,
                            const std::vector<Obstacle>& obs,const ArcEscapeOptions& o) {
 auto x=context(tr,s0,d0,obs,o);return x.clearance(tr.s_diff(s,s0),d,heading);
}
std::optional<ArcEscape> find_arc_escape(const TrackGeometry& tr,double s,double d,double heading,
                                         const std::vector<Obstacle>& obs,const ArcEscapeOptions& o) {
 auto x=context(tr,s,d,obs,o);
 if(x.goal<=0)return ArcEscape{};                                  // nothing ahead to drive round
 if(!std::isfinite(o.kappa0) || o.krate<=0) {                       // the wheels go over at once: start each arc on its own curvature
  ArcEscapeOptions oi=o;oi.krate=0;oi.kappa0=NAN;
  Ctx xi{tr,oi,s,x.boxes,x.goal};
  return xi.search(start_pose(d,heading,oi,0.));
 }
 return x.search(start_pose(d,heading,o,0.));
}
bool arc_escape_way_after(const TrackGeometry& tr,double s,double d,double heading,double k,double dist,
                          const std::vector<Obstacle>& obs,const ArcEscapeOptions& o) {
 auto x=context(tr,s,d,obs,o);
 if(x.goal<=0)return true;
 ArcEscapeOptions of=o;of.first_only=true;
 Ctx xf{tr,of,s,x.boxes,x.goal};
 Pose p=start_pose(d,heading,of,k);
 for(int a=1;a*of.step<=dist+1e-9;++a){xf.advance(p,k);if(xf.clearance(p)<of.margin)return false;if(p.rs>=x.goal)return true;}
 return xf.search(p).has_value();
}
std::vector<Obstacle> arc_escape_remember(const TrackGeometry& tr,ArcEscapeMemory& mem,const std::vector<Obstacle>& seen,
                                          double now,double keep,double near) {
 mem.erase(std::remove_if(mem.begin(),mem.end(),[&](const auto& m){return now-m.second>keep+1e-9;}),mem.end());
 for(const auto& b:seen) {
  bool merged=false;
  for(auto& [m,t]:mem) {
   const double ml=std::max(tr.s_diff(m.s_end,m.s_start),0.),b0=tr.s_diff(b.s_start,m.s_start),b1=b0+std::max(tr.s_diff(b.s_end,b.s_start),0.);
   if(b1<-near || b0>ml+near || b.d_hi<m.d_lo-near || b.d_lo>m.d_hi+near)continue;
   const double base=m.s_start;
   m.s_start=base+std::min(0.,b0);m.s_end=base+std::max(ml,b1);
   m.d_lo=std::min(m.d_lo,b.d_lo);m.d_hi=std::max(m.d_hi,b.d_hi);t=now;merged=true;break;
  }
  if(!merged)mem.push_back({b,now});
 }
 std::vector<Obstacle> out;out.reserve(mem.size());
 for(const auto& m:mem)out.push_back(m.first);
 return out;
}
}
