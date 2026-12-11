// Test-only trace writer. Serializes elements, never object storage or padding.
#include "group_evaluator.hpp"
#include "mppi.hpp"
#include <nlohmann/json.hpp>
#include <fstream>
#include <iostream>
using namespace mppi_racer;
using nlohmann::json;
namespace mppi_racer::b {
struct GroupPlannerTestAccess {
 static Array memory(const GroupPlanner& g){Array a;for(auto m:g.mem_)a.insert(a.end(),{m.s,m.d,double(m.side)});return a;}
};
}
struct Writer {
 std::ofstream bin;json meta=json::array();json frame;
 explicit Writer(const std::string& p):bin(p+".bin",std::ios::binary){}
 void put(const std::string& key,const double* data,std::size_t n,std::vector<std::size_t> shape) {
 auto pos=static_cast<std::size_t>(bin.tellp())/sizeof(double);
 if(n)bin.write(reinterpret_cast<const char*>(data),n*sizeof(double));
 frame[key]={{"offset",pos},{"shape",shape},{"size",n}};
 }
 void array(const std::string& key,const Array& a){put(key,a.data(),a.size(),{a.size()});}
 void scalar(const std::string& key,double x){put(key,&x,1,{});}
};
int main(int argc,char** argv){try{
 if(argc!=4)throw std::runtime_error("phase2_trace INPUT.json OUTPUT_PREFIX off|y|yclip");
 std::ifstream in(argv[1]);json j;in>>j;
 const auto& cfg=j.at("params");MPPIParams p;
 // Generated from the Phase 1 public parameter names, shared by both builds.
#define LOAD(name) if(cfg.contains(#name))p.name=cfg.at(#name);
#include "trace_params.inc"
#undef LOAD
 b::Options o;o.half_width=p.half_width;o.range=p.grp_range;o.gap=p.grp_gap;
 o.c_pref=p.grp_c_pref;o.c_min=p.grp_c_min;o.kappa_max=p.grp_kappa_max;o.shift_ay=p.grp_shift_ay;
 o.release=p.grp_release;o.clip=p.grp_clip;o.clip_margin=p.grp_clip_margin;o.switching=p.grp_switch;
 o.switch_margin=p.grp_switch_margin;o.switch_lock=p.grp_switch_lock;o.clearance=p.grp_clearance;
 o.cl_thr=p.grp_cl_thr;o.cl_w=p.grp_cl_w;
 const std::string mode=argv[3];
#ifdef ADP_PHASE2_TRACE
 if(mode!="off") {
 p.grp_plan=1;p.grp_clearance=1;p.grp_cl_w=50.;p.grp_c_min=.05;p.bounds_margin=.08;
 p.margin_squeeze=1;p.squeeze_floor_d=.05;p.squeeze_slack=.04;
 o.merge=1;o.ramp_k=1;o.pair_w=0.;o.clearance=1;o.cl_w=50.;o.c_min=.05;
 if(mode=="yclip"){p.grp_clip=2;p.grp_clip_margin=.05;o.clip=2;o.clip_margin=.05;}
 }
#else
 if(mode!="off")throw std::runtime_error("Phase 1 supports only off");
#endif
 const auto& t=j.at("track");TrackGeometry track(t.at("x"),t.at("y"),t.at("v"),t.at("l"),t.at("r"));
 b::GroupPlanner group(track.data(),o);double now=0;
 MPPI planner(track,p,2026,[&]{return now;});Writer out(argv[2]);
 planner.bind_group_planner(group,[&](const GroupPlan& g,const costs::Field& q){
 out.array("knots_s",g.knots_s);out.array("knots_d",g.knots_d);
 Array sides(g.sides.begin(),g.sides.end());out.array("sides",sides);
 out.scalar("group_cost",g.cost);out.scalar("n",g.n);out.scalar("car_s",g.car_s);
 return b::evaluate(g,q);
 });
 const std::size_t K=p.samples,T=p.horizon;
 for(const auto& row:j.at("frames")) {
 out.frame=json::object();now=row.at("time");
 Noise noise({K,T,2});for(std::size_t k=0;k<K;++k)for(std::size_t t=0;t<T;++t)for(int c=0;c<2;++c)noise.at({k,t,std::size_t(c)})=row.at("noise")[k][t][c];
 planner.noise_source=[&](const NoiseRequest&){return noise;};
 std::vector<Obstacle> obs;for(auto a:row.at("obstacles"))obs.push_back({a[0],a[1],a[2],a[3],a[4],a[5]});
 auto st=row.at("state");StepTrace trace;
 auto result=planner.step_traced(trace,{st[0],st[1],st[2],st[3]},obs,row.at("shift"),row.at("steer_now").get<double>());
 out.put("candidates",trace.candidates.data(),K*T*2,{K,T,2});
 out.put("stage",trace.stages.values.data(),trace.stages.values.size(),trace.stages.shape);
 out.put("ttc",trace.ttc.values.data(),trace.ttc.values.size(),trace.ttc.shape);
 out.array("totals",trace.totals);out.array("weights",trace.weights);
 out.put("mean_controls",planner.u.data(),T*2,{T,2});
 Array traj;for(auto a:result.traj)traj.insert(traj.end(),a.begin(),a.end());
 out.put("trajectory",traj.data(),traj.size(),{T+1,4});out.array("steer_plan",result.steer_plan);
 out.scalar("steer",result.steer);out.scalar("accel",result.accel);out.scalar("speed",result.speed);
 out.scalar("min_ttc",result.min_ttc);out.scalar("shield",double(result.shield));out.scalar("cost",result.cost);
 out.array("memory",b::GroupPlannerTestAccess::memory(group));out.meta.push_back(out.frame);
 }
 std::ofstream meta(std::string(argv[2])+".json");meta<<out.meta;
 if(!out.bin || !meta)throw std::runtime_error("trace write failed");
 std::cout<<"PASS trace "<<out.meta.size()<<" callbacks "<<mode<<"\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
