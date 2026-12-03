#include "control_core.hpp"
#include <nlohmann/json.hpp>
#include <iostream>
using namespace mppi_racer;using nlohmann::json;
namespace mppi_racer::b {struct ControlCoreTestAccess {static std::unique_ptr<PlannerRuntime> take(ControlCore& c){return std::move(c.planner_);}
 static bool active(const ControlCore& c){return c.release_ && c.release_->state().active;}
 static double target(const ControlCore& c){return c.steering_.target_angle();}
 static void inject(ControlCore& c,std::unique_ptr<PlannerRuntime> p){c.planner_=std::move(p);}};}
struct Stub:PlannerRuntime {
 MPPIResult result;json seen;std::unique_ptr<PlannerRuntime> actual;
 void bind_group_planner(mppi_racer::GroupPlanner&,GroupEvaluator)override{}
 std::optional<int> current_idx()const override{return 0;}
 double speed_profile(int)const override{return 2.;}
 void apply_speed_profile(PreparedSpeedProfile p)override{actual->apply_speed_profile(std::move(p));}
 MPPIResult step(const State& s,const std::vector<Obstacle>& obs,bool shift,std::optional<double> steer,Profile*)override{seen={{"state",{s.x,s.y,s.yaw,s.v}},{"shift",shift},{"steer_now",*steer}};json boxes=json::array();for(auto o:obs)boxes.push_back({o.s_start,o.s_end,o.d_lo,o.d_hi,o.vs,o.vd});seen["obstacles"]=boxes;return result;}
};
int main(){json j;std::cin>>j;MPPIParams p;const auto& cfg=j["params"];
#define LOAD(name) if(cfg.contains(#name))p.name=cfg.at(#name);
#include "trace_params.inc"
#undef LOAD
 b::NodeConfig c;
#define SET(name) if(cfg.contains(#name))c.name=cfg.at(#name);
 SET(delay_comp_s) SET(steer_lpf_alpha) SET(speed_lookahead_steps) SET(speed_lookahead_vmin) SET(start_cap_s) SET(start_speed_cap) SET(unstick_s) SET(unstick_hold_s) SET(unstick_speed) SET(shield_stop_dist) SET(shield_fix) SET(cond_decel) SET(raw_obstacles) SET(shield_stuck_escape)
#undef SET
 if(cfg.contains("vis_s")){c.vis_s=cfg["vis_s"].get<Array>();c.vis_v=cfg["vis_v"].get<Array>();}
 b::ControlCore core(p,c);auto t=j["track"];core.waypoints(t["x"],t["y"],t["v"],t["l"],t["r"]);
 auto stub=std::make_unique<Stub>();auto ptr=stub.get();ptr->actual=b::ControlCoreTestAccess::take(core);b::ControlCoreTestAccess::inject(core,std::move(stub));json out=json::array();
 for(auto row:j["frames"]){double now=row["time"];if(row.value("update",false))core.waypoints(t["x"],t["y"],Array(t["x"].size(),2.),t["l"],t["r"]);auto s=row["state"];if(row.value("pose",true))core.pose(s[0],s[1],s[2],now);core.odometry(s[3]);
 std::vector<Obstacle> obs;for(auto o:row["obstacles"])obs.push_back({o[0],o[1],o[2],o[3],o[4],o[5]});core.tracked(obs,now);
 std::vector<std::array<double,4>> raw;for(auto o:row["raw"])raw.push_back({o[0],o[1],o[2],o[3]});core.raw(now,raw);
 auto v=row["result"];ptr->result.steer=v[0];ptr->result.accel=v[1];ptr->result.speed=v[2];ptr->result.shield=v[3];ptr->result.min_ttc=.25;ptr->result.traj=row["traj"].get<Trajectory>();ptr->seen=nullptr;
 b::ControlTrace trace;trace.capture_stages=true;auto cmd=core.control(now,&trace);json result={{"seen",ptr->seen}};
 if(cmd){result["command"]={cmd->steer,cmd->speed};core.published(j.value("wire_feedback",false)?double(float(cmd->steer)):cmd->steer,j.value("wire_feedback",false)?double(float(cmd->speed)):cmd->speed,now);}else result["command"]=nullptr;
 result["stages"]=trace.stages;result["raw_n"]=json::array();if(core.raw_confirmer())for(auto a:core.raw_confirmer()->candidates())result["raw_n"].push_back(a.n);
 result["active"]=b::ControlCoreTestAccess::active(core);result["target"]=b::ControlCoreTestAccess::target(core);result["status"]=trace.status;result["observer"]=core.observer(now);out.push_back(result);
 }std::cout<<out;
}
