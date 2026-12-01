#include "group_evaluator.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
using nlohmann::json;
namespace mppi_racer::b {
struct GroupPlannerTestAccess {
 static json memory(const GroupPlanner& p) {
  json out=json::array();
  for(auto m:p.mem_)out.push_back({{"s",m.s},{"d",m.d},{"side",m.side}});
  return out;
 }
};
}
int main(){
 try {
 json j;std::cin>>j;mppi_racer::Track t{};t.length=j["length"];t.spacing=j["spacing"];t.n=j["left"].size();
 t.d_left=j["left"].get<mppi_racer::Array>();t.d_right=j["right"].get<mppi_racer::Array>();t.kappa=j["kappa"].get<mppi_racer::Array>();
 mppi_racer::b::Options p;
#define SET(x) if(j["options"].contains(#x))p.x=j["options"][#x];
 SET(half_width) SET(range) SET(gap) SET(c_pref) SET(c_min) SET(kappa_max) SET(shift_ay) SET(release) SET(w_clear) SET(kappa_hard) SET(clip_margin) SET(switch_margin) SET(switch_lock) SET(cl_thr) SET(cl_w) SET(clip) SET(switching) SET(clearance) SET(merge) SET(ramp_k) SET(pair_w)
 mppi_racer::b::GroupPlanner gp(t,p);json result=json::array();
 for(auto call:j["calls"]){
 if(call.value("clear",false))gp.clear_memory();
 std::vector<mppi_racer::Obstacle> obs;for(auto o:call["obs"])obs.push_back({o[0],o[1],o[2],o[3],o[4],o[5]});
 auto r=gp.plan(call["s"],call["d"],call["v"],obs);
 if(!r){result.push_back({{"plan",nullptr},{"memory",mppi_racer::b::GroupPlannerTestAccess::memory(gp)}});continue;}
 auto values=call["query"].get<mppi_racer::Array>();
 auto out=mppi_racer::b::evaluate(*r,mppi_racer::costs::Field({values.size()},values));
 json plan={{"knots_s",r->knots_s},{"knots_d",r->knots_d},{"sides",r->sides},{"cost",r->cost},{"n",r->n},{"dref",out.values}};
 result.push_back({{"plan",plan},{"memory",mppi_racer::b::GroupPlannerTestAccess::memory(gp)}});
 }
 std::cout<<result;
 }catch(const std::exception& e){std::cerr<<e.what();return 1;}
}
