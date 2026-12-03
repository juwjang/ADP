#include "escape_track.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
#include <cmath>
using namespace mppi_racer;
using nlohmann::json;
json number(double v){if(std::isinf(v))return v>0?json("inf"):json("-inf");if(std::isnan(v))return "nan";return v;}
double input_number(const json& v){if(!v.is_string())return v.get<double>();auto s=v.get<std::string>();if(s=="nan")return NAN;if(s=="inf")return INFINITY;if(s=="-inf")return -INFINITY;throw std::invalid_argument("invalid number");}
json optional(std::optional<double> v){return v?number(*v):json(nullptr);}
namespace mppi_racer::b {struct ShieldStuckReleaseTestAccess {
 static auto safe(const ShieldStuckRelease& r,const State& st,double s,double d,double steer,const std::vector<Obstacle>& obs,const Track& tr,const Projector& p,double speed){return r.safe(st,s,d,steer,obs,tr,p,speed);}
};}
int main() {
 json j;std::cin>>j;
 b::EscapeConfig c;
#define OPT(x) if(j["config"].contains(#x))c.x=j["config"][#x];
 OPT(hold_s) OPT(stationary_s_max) OPT(v_max) OPT(accel_min) OPT(ttc_min) OPT(ahead_min)
 OPT(corridor_min) OPT(wall_min) OPT(pred_gap_min) OPT(speed) OPT(speed_min) OPT(predict_s)
 b::ShieldStuckRelease release(c,.155,.29,.25,.33,1.5,.5);
 Track track{};track.length=100;track.spacing=.1;track.n=1000;
 track.d_left=Array(1000,j.value("wall",1.2));track.d_right=track.d_left;
 b::Projector project=[](double x,double y,int) {
  double s=x-100*std::floor(x/100),a=s/.1,f=std::floor(a),r=a-f;
  int idx=int(f+(r>.5 || (r==.5 && std::fmod(f,2)!=0)))%1000;
  return b::ProbeProjection{idx,s,y};
 };
 std::unique_ptr<TrackGeometry> geometry;
 if(j.contains("track")) {
  auto a=j["track"];geometry=std::make_unique<TrackGeometry>(a["x"].get<Array>(),a["y"].get<Array>(),a["v"].get<Array>(),a["left"].get<Array>(),a["right"].get<Array>());
  track=geometry->data();project=b::projector(*geometry);
 }
 json result=json::array();
 for(auto row:j["calls"]) {
  if(row.value("reset",false))release.reset();
  if(row.contains("observe_before"))release.observe(row["observe_before"]);
  auto st=row["state"];std::vector<Obstacle> obs;
  for(auto o:row["obs"])obs.push_back({o[0],o[1],o[2],o[3],o[4],o[5]});
  if(j.value("safe_direct",false)) {
   auto q=b::ShieldStuckReleaseTestAccess::safe(release,{st[0],st[1],st[2],st[3]},row["s"],row["d"],row["steer"],obs,track,project,row.value("speed",c.speed));
   json details=json::object();details["reason"]=q.second.reason;
   for(auto [k,v]:q.second.values)details[k]=number(v);
   for(auto [k,v]:q.second.flags)details[k]=v;
   result.push_back({{"ok",q.first},{"details",details}});continue;
  }
  auto r=release.consider(row["now"],{st[0],st[1],st[2],st[3]},row["s"],row["d"],row["steer"],
   row["shield"],input_number(row["accel"]),input_number(row["ttc"]),obs,track,project,row.value("stop",false));
  release.observe(row.value("observe",r.value_or(0.)));
  auto q=release.state();json details=json::object();
  if(!q.last_details.reason.empty())details["reason"]=q.last_details.reason;
  for(auto [k,v]:q.last_details.values)details[k]=number(v);
  for(auto [k,v]:q.last_details.flags)details[k]=v;
  result.push_back({{"output",optional(r)},{"hold_start",optional(q.hold_start)},{"hold_pos_s",optional(q.hold_pos_s)},
   {"last_t",optional(q.last_t)},{"last_speed",optional(q.last_speed)},{"active",q.active},{"details",details}});
 }
 std::cout<<result;
}
