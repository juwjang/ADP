#include "raw_confirm.hpp"
#include "frenet.hpp"
#include <algorithm>
namespace mppi_racer::b {
// RawConfirmer::RawConfirmer 함수는 주성호 담당
RawConfirmer::RawConfirmer(const Track& t,RawConfig c):track_(t),config_(c) {}
// RawConfirmer::valid 함수는 주성호 담당
bool RawConfirmer::valid(const std::array<double,4>& d) const {
 double size=std::max(d[1]-d[0],d[3]-d[2]);
 if(!(config_.min_size<=size && size<=config_.max_size))return false;
 auto i=detail::index(.5*(d[0]+d[1]),track_);
 double dc=.5*(d[2]+d[3]);
 return -(track_.d_right[i]-config_.bounds_margin)<=dc &&
 dc<=track_.d_left[i]-config_.bounds_margin;
}
// RawConfirmer::update 함수는 주성호 담당
void RawConfirmer::update(double t,const std::vector<std::array<double,4>>& dets,
                         std::optional<double> car_s) {
 std::vector<bool> seen(candidates_.size(),false);
 for(const auto& d:dets) {
  if(!valid(d))continue;
  double sc=.5*(d[0]+d[1]),dc=.5*(d[2]+d[3]),bd=config_.assoc_dist;
  std::optional<std::size_t> best;
  for(std::size_t j=0;j<candidates_.size();++j) {
   if(seen[j])continue;
   const auto& o=candidates_[j].obs;
   double dist=std::hypot(detail::difference(sc,.5*(o[0]+o[1]),track_),dc-.5*(o[2]+o[3]));
   if(dist<bd){best=j;bd=dist;}
  }
  if(!best){candidates_.push_back({d,1,t,t,false});seen.push_back(true);}
  else {
   auto& c=candidates_[*best];
   if(t-c.last>config_.max_gap_s && !c.done)c.n=0;
   ++c.n;double a=1./std::min(c.n,10);
   for(int k=0;k<4;++k)c.obs[k]=(1-a)*c.obs[k]+a*d[k];
   c.last=t;if(c.n>=config_.confirm_frames)c.done=true;
   seen[*best]=true;
  }
 }
 candidates_.erase(std::remove_if(candidates_.begin(),candidates_.end(),[&](const auto& c){
  if(t-c.last>config_.ttl_s)return true;
  if(car_s && c.done && detail::difference(*car_s,c.obs[1],track_)>2)return true;
  return !c.done && t-c.last>config_.max_gap_s && c.n<config_.confirm_frames &&
         t-c.last>2*config_.max_gap_s;
 }),candidates_.end());
}
// RawConfirmer::confirmed 함수는 주성호 담당
std::vector<Obstacle> RawConfirmer::confirmed() const {
 std::vector<Obstacle> out;
 for(const auto& c:candidates_)if(c.done)out.push_back({c.obs[0],c.obs[1],c.obs[2],c.obs[3],0,0});
 return out;
}
// merge_obstacles 함수는 주성호 담당
std::vector<Obstacle> merge_obstacles(const std::vector<Obstacle>& pub,
 const std::vector<Obstacle>& raw,const Track& tr,double ts,double td) {
 auto out=pub;
 for(auto c:raw) {
  bool duplicate=false;
  for(auto p:pub)
   if(std::abs(detail::difference(.5*(c.s_start+c.s_end),.5*(p.s_start+p.s_end),tr))<ts &&
      std::abs(.5*(c.d_lo+c.d_hi)-.5*(p.d_lo+p.d_hi))<td){duplicate=true;break;}
  if(!duplicate)out.push_back(c);
 }
 return out;
}
}
