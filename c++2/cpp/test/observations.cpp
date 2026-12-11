#include "raw_confirm.hpp"
#include "cond_decel.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
using namespace mppi_racer;
using nlohmann::json;
std::vector<Obstacle> boxes(const json& j) {
 std::vector<Obstacle> out;
 for(auto a:j)out.push_back({a[0],a[1],a[2],a[3],a[4],a[5]});
 return out;
}
json pack(const std::vector<Obstacle>& obs) {
 json out=json::array();for(auto o:obs)out.push_back({o.s_start,o.s_end,o.d_lo,o.d_hi,o.vs,o.vd});return out;
}
int main() {
 json j;std::cin>>j;
 Track t{};t.length=40;t.spacing=.1;t.n=400;
 t.d_left=Array(400,1);t.d_right=Array(400,1);
 if(j.contains("track")) {auto a=j["track"];t.length=a["length"];t.spacing=a["spacing"];t.d_left=a["left"].get<Array>();t.d_right=a["right"].get<Array>();t.n=t.d_left.size();}
 b::RawConfig c;c.confirm_frames=j.value("frames",3);c.min_size=j.value("min_size",.15);
 b::RawConfirmer raw(t,c);json out=json::array();
 for(auto row:j["calls"]) {
  std::optional<double> car;if(!row["car"].is_null())car=row["car"].get<double>();
  raw.update(row["t"],row["dets"].get<std::vector<std::array<double,4>>>(),car);
  json candidates=json::array();
  for(auto r:raw.candidates())candidates.push_back({{"obs",r.obs},{"n",r.n},{"last",r.last},{"first",r.first},{"done",r.done}});
  auto confirmed=raw.confirmed();auto published=boxes(row["pub"]);
  auto merged=b::merge_obstacles(published,confirmed,t);
  double cap=b::cond_decel_cap(t,row.value("s",0.),row.value("d",0.),merged,.15,.25);
  out.push_back({{"candidates",candidates},{"confirmed",pack(confirmed)},{"merged",pack(merged)},
    {"cap",std::isinf(cap)?json("inf"):json(cap)}});
 }
 std::cout<<out;
}
