#include "control_core.hpp"
#include "mppi_racer/array.hpp"
#include "group_evaluator.hpp"
#include <gtest/gtest.h>
#include <cmath>
using namespace mppi_racer;
namespace mppi_racer::b {
struct ControlCoreTestAccess {
 static void invalid_reset_params(ControlCore& c){c.p_.margin_squeeze=1;c.p_.squeeze_floor_d=0.;}
 static double target(const ControlCore& c){return c.steering_.target_angle();}
 static void evaluator(ControlCore& c,PlannerRuntime::GroupEvaluator fn) {
  c.planner_->bind_group_planner(*c.group_,std::move(fn));
 }
 static void planner(ControlCore& c,std::unique_ptr<PlannerRuntime> p){c.planner_=std::move(p);}
};
struct GroupPlannerTestAccess {
 static Options options(const GroupPlanner& g){return g.p_;}
 static std::vector<std::tuple<double,double,int>> snapshot(const GroupPlanner& g) {
  std::vector<std::tuple<double,double,int>> out;
  for(auto m:g.mem_)out.emplace_back(m.s,m.d,m.side);
  return out;
 }
};
}
struct Fixture {
 Array x,y,v=Array(60,1),l=Array(60,2),r=l;
 Fixture(){for(int i=0;i<60;++i){double a=2*3.14159265358979323846*i/60;x.push_back(10*cos(a));y.push_back(10*sin(a));}}
 bool load(b::ControlCore& c){return c.waypoints(x,y,v,l,r);}
};
TEST(Control, ReadinessStaleAndFaultLatch) {
 MPPIParams p;p.samples=64;p.horizon=10;
 b::ControlCore c(p);Fixture f;
 EXPECT_FALSE(c.control(0));ASSERT_TRUE(f.load(c));EXPECT_FALSE(c.control(0));
 c.pose(10,0,1.57079632679,0);EXPECT_FALSE(c.control(0));c.odometry(-.1);
 auto good=c.control(0);ASSERT_TRUE(good);EXPECT_FALSE(good->stop);
 auto stop=c.control(1);ASSERT_TRUE(stop);EXPECT_TRUE(stop->stop);EXPECT_DOUBLE_EQ(stop->speed,0);
 c.pose(10,0,1.57079632679,1);c.odometry(NAN);stop=c.control(1);
 ASSERT_TRUE(stop);EXPECT_TRUE(c.faulted());EXPECT_DOUBLE_EQ(stop->steer,0);
 c.odometry(0);c.pose(10,0,1.57079632679,1.025);
 EXPECT_TRUE(c.control(1.025)->stop);
}
TEST(Control, SpeedUpdateAndDeferredRawReset) {
 MPPIParams p;p.samples=64;p.horizon=10;p.grp_plan=1;p.pp_fraction=.25;
 b::NodeConfig n;n.raw_obstacles=true;
 b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 c.pose(10,0,1.57079632679,0);c.odometry(0);
 std::vector<std::array<double,4>> det{{2,2.3,-.15,.15}};
 c.raw(0,det);c.raw(.025,det);ASSERT_EQ(c.raw_confirmer()->candidates()[0].n,2);
 c.tracked({{2,2.3,-.15,.15,0,0}});
 ASSERT_TRUE(c.control(.025));
 auto track=c.geometry();auto dto=&track->data();auto planner=c.planner();auto group=c.group();auto raw=c.raw_confirmer();
 auto memory=b::GroupPlannerTestAccess::snapshot(*group);ASSERT_FALSE(memory.empty());
 auto gen=c.generation();
 EXPECT_TRUE(f.load(c));EXPECT_EQ(c.generation(),gen);
 f.v=Array(60,2);ASSERT_TRUE(f.load(c));
 EXPECT_EQ(c.geometry(),track);EXPECT_EQ(&c.geometry()->data(),dto);EXPECT_EQ(c.planner(),planner);EXPECT_EQ(c.group(),group);
 EXPECT_EQ(b::GroupPlannerTestAccess::snapshot(*c.group()),memory);
 EXPECT_NEAR(c.geometry()->data().vx.front(),2.,1e-12);
 EXPECT_EQ(c.generation(),gen+1);EXPECT_FALSE(c.planner()->current_idx());
 EXPECT_EQ(c.raw_confirmer(),raw);EXPECT_EQ(c.raw_confirmer()->candidates()[0].n,2);
 c.pose(10,0,1.57079632679,.05);ASSERT_TRUE(c.control(.05));EXPECT_TRUE(c.planner()->current_idx());
 c.raw(.05,det);ASSERT_EQ(c.raw_confirmer()->candidates().size(),1);EXPECT_EQ(c.raw_confirmer()->candidates()[0].n,1);
 f.v[0]=NAN;EXPECT_FALSE(f.load(c));EXPECT_EQ(c.generation(),gen+1);
 f.v[0]=2;f.x[0]+=.1;EXPECT_FALSE(f.load(c));EXPECT_TRUE(c.faulted());
 EXPECT_TRUE(c.control(.075)->stop);
}


TEST(Control, ActualEvaluatorFailuresLatchAtEachStage) {
 for(int stage=0;stage<3;++stage) {
  MPPIParams p;p.samples=64;p.horizon=10;p.grp_plan=1;p.pp_fraction=.25;
  b::ControlCore c(p);Fixture f;ASSERT_TRUE(f.load(c));
  c.pose(10,0,1.57079632679,0);c.odometry(0);c.tracked({{2,2.3,-.15,.15,0,0}});
  int calls=0,failures=0;
  b::ControlCoreTestAccess::evaluator(c,[&](const GroupPlan& plan,const costs::Field& q){
   ++calls;
   bool hit=stage==0?q.shape.empty():q.shape.size()==2&&(stage==1?q.shape[0]>1:q.shape[0]==1);
   if(hit){++failures;auto bad=b::evaluate(plan,q);bad.values.push_back(0);return bad;}
   return b::evaluate(plan,q);
  });
  auto out=c.control(0);ASSERT_TRUE(out);EXPECT_TRUE(out->stop);EXPECT_TRUE(c.faulted());
  EXPECT_EQ(failures,1);EXPECT_DOUBLE_EQ(out->steer,0);EXPECT_DOUBLE_EQ(out->speed,0);
  int before=calls;c.pose(10,0,1.57079632679,.025);
  EXPECT_TRUE(c.control(.025)->stop);EXPECT_EQ(calls,before);
 }
}
namespace {
struct NonfinitePlanner:PlannerRuntime {
 int field;
 explicit NonfinitePlanner(int f):field(f){}
 void bind_group_planner(mppi_racer::GroupPlanner&,GroupEvaluator)override{}
 std::optional<int> current_idx()const override{return 0;}
 double speed_profile(int)const override{return 1;}
 void apply_speed_profile(PreparedSpeedProfile)override{}
 MPPIResult step(const State&,const std::vector<Obstacle>&,bool,std::optional<double>,Profile*)override{
  MPPIResult r{};r.steer=.1;r.accel=1;r.speed=1;r.min_ttc=INFINITY;r.traj={{0,0,0,0},{0,0,0,1}};
  if(field==0)r.steer=NAN;if(field==1)r.accel=INFINITY;if(field==2)r.speed=NAN;
  if(field==4)throw std::runtime_error("injected step failure");
  return r;
 }
};
}
TEST(Control, NonfiniteCommandsAndNormalInfiniteTtc) {
 for(int field=0;field<5;++field){
  b::ControlCore c;Fixture f;ASSERT_TRUE(f.load(c));
  b::ControlCoreTestAccess::planner(c,std::make_unique<NonfinitePlanner>(field));
  c.pose(10,0,1.57079632679,0);c.odometry(0);
  auto out=c.control(0);ASSERT_TRUE(out);
  EXPECT_EQ(out->stop,field!=3);EXPECT_EQ(c.faulted(),field!=3);
  if(field!=3){EXPECT_DOUBLE_EQ(out->speed,0);EXPECT_DOUBLE_EQ(out->steer,0);}
 }
}

TEST(Control, Phase2ParametersReachActualGroup) {
 for(int mode=0;mode<3;++mode) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;
 p.margin_squeeze=mode?1:0;p.squeeze_floor_d=mode?.05:.10;p.squeeze_slack=.04;
 p.grp_clearance=1;p.grp_cl_w=mode?50.:1000.;p.grp_c_min=mode?.05:.10;
 p.bounds_margin=mode?.08:.10;
 b::NodeConfig n;n.grp_merge=mode?1:0;n.grp_ramp_k=mode?1:0;n.grp_pair_w=mode==2?8.:0.;
 b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 const auto o=b::GroupPlannerTestAccess::options(*c.group());
 EXPECT_EQ(o.merge,n.grp_merge);EXPECT_EQ(o.ramp_k,n.grp_ramp_k);EXPECT_DOUBLE_EQ(o.pair_w,n.grp_pair_w);
 EXPECT_EQ(o.clearance,p.grp_clearance);EXPECT_DOUBLE_EQ(o.cl_w,p.grp_cl_w);EXPECT_DOUBLE_EQ(o.c_min,p.grp_c_min);
 c.pose(10,0,1.57079632679,0);c.odometry(2.4);c.tracked({{4,4.3,-.05,.25,0,0},{5.5,5.8,-1.05,-.75,0,0}});
 ASSERT_TRUE(c.control(0));EXPECT_FALSE(c.faulted());
 EXPECT_FALSE(b::GroupPlannerTestAccess::snapshot(*c.group()).empty());
 }
}

TEST(Control, SqueezeValidationReachesAFactory) {
 Fixture f;MPPIParams p;p.margin_squeeze=1;p.squeeze_floor_d=0.;
 b::ControlCore invalid(p);EXPECT_FALSE(f.load(invalid));
 p.margin_squeeze=0;b::ControlCore disabled(p);EXPECT_TRUE(f.load(disabled));
}

// Exercise A's own validation at every evaluation boundary, through ControlCore.
TEST(Control, H3MalformedResponseMatrixKeepsStopLatched) {
 for(int stage=0;stage<3;++stage)for(int fault=0;fault<6;++fault) {
  SCOPED_TRACE(::testing::Message()<<"stage="<<stage<<" fault="<<fault);
  MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.pp_fraction=.25;p.shield_speed=1.5;
  b::NodeConfig n;n.shield_stuck_escape=true;n.unstick_s=.001;n.unstick_speed=2.;
  b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  c.pose(10,0,1.57079632679,0);c.odometry(0);c.tracked({{2,2.3,-.15,.15,0,0}});
  c.published(.2,0.,0.); // A real prior steering target must be replaced by stop.
  int calls=0,failures=0;
  b::ControlCoreTestAccess::evaluator(c,[&](const GroupPlan& plan,const costs::Field& q){
   ++calls;
   bool hit=stage==0?q.shape.empty():q.shape.size()==2&&(stage==1?q.shape[0]>1:q.shape[0]==1);
   auto value=b::evaluate(plan,q);
   if(hit) {
    ++failures;
    switch(fault) {
     case 0: value.shape={value.values.size(),1,1};break;
     case 1: value.values.pop_back();break;
     case 2: value.values.push_back(0.);break;
     case 3: value.values.clear();break;
     case 4: throw std::runtime_error("injected evaluator exception");
     case 5: if(value.shape.empty())value.shape={1};else ++value.shape.back();break;
    }
   }
   return value;
  });
  auto result=c.control(.025);ASSERT_TRUE(result);EXPECT_TRUE(result->stop);EXPECT_TRUE(c.faulted());
  EXPECT_EQ(failures,1);EXPECT_DOUBLE_EQ(result->steer,0.);EXPECT_DOUBLE_EQ(result->speed,0.);
  c.published(float(result->steer),float(result->speed),.025);
  EXPECT_DOUBLE_EQ(b::ControlCoreTestAccess::target(c),0.);
  const int before=calls;
  for(double now:{.05,1.,3.}) {
   c.pose(10,0,1.57079632679,now);auto stopped=c.control(now);ASSERT_TRUE(stopped);
   EXPECT_TRUE(stopped->stop);EXPECT_DOUBLE_EQ(stopped->steer,0.);EXPECT_DOUBLE_EQ(stopped->speed,0.);
   EXPECT_EQ(calls,before);EXPECT_EQ(failures,1);EXPECT_TRUE(c.faulted());
   c.published(float(stopped->steer),float(stopped->speed),now);
   EXPECT_DOUBLE_EQ(b::ControlCoreTestAccess::target(c),0.);
  }
 }
}

TEST(Control, ExplicitResetRequiresFreshStoppedInputsAndRejectsGeometryFault) {
 MPPIParams p;p.samples=8;p.horizon=5;b::ControlCore c(p);Fixture f;ASSERT_TRUE(f.load(c));
 c.pose(10,0,1.57079632679,0);c.odometry(NAN);ASSERT_TRUE(c.control(0)->stop);
 EXPECT_FALSE(c.reset_explicit(0));
 c.odometry(0.,.1);c.pose(10,0,1.57079632679,.1);c.tracked({},.1);
 EXPECT_FALSE(c.reset_explicit(.1)); // no confirmed stop publication
 c.published(0,0,.1);EXPECT_FALSE(c.reset_explicit(1.));
 auto generation=c.generation();ASSERT_TRUE(c.reset_explicit(.1));EXPECT_FALSE(c.faulted());
 EXPECT_EQ(c.generation(),generation+1);EXPECT_FALSE(c.planner()->current_idx());
 EXPECT_TRUE(b::GroupPlannerTestAccess::snapshot(*c.group()).empty());
 EXPECT_DOUBLE_EQ(b::ControlCoreTestAccess::target(c),0.);
 auto result=c.control(.125);ASSERT_TRUE(result);EXPECT_FALSE(result->stop);
 f.x[0]+=.1;EXPECT_FALSE(f.load(c));c.published(0,0,.125);
 c.odometry(0.,.125);c.pose(10,0,1.57079632679,.125);c.tracked({},.125);
 EXPECT_FALSE(c.reset_explicit(.125));EXPECT_TRUE(c.faulted());
}

TEST(Control, TraceDoesNotChangeActualCommands) {
 MPPIParams p;p.samples=8;p.horizon=5;b::ControlCore a(p),b(p);Fixture f;
 ASSERT_TRUE(f.load(a));ASSERT_TRUE(f.load(b));
 for(int i=0;i<40;++i){double now=i*.025;
 a.pose(10,0,1.57079632679,now);b.pose(10,0,1.57079632679,now);a.odometry(1.);b.odometry(1.);
 b::ControlTrace trace;auto x=a.control(now),y=b.control(now,&trace);ASSERT_TRUE(x);ASSERT_TRUE(y);
 EXPECT_DOUBLE_EQ(x->steer,y->steer);EXPECT_DOUBLE_EQ(x->speed,y->speed);
 EXPECT_GT(trace.step_begin_ns,0);EXPECT_GE(trace.step_end_ns,trace.step_begin_ns);EXPECT_GE(trace.post_end_ns,trace.step_end_ns);
 EXPECT_EQ(trace.profile.size(),7u);
 }
}

TEST(Control, InvalidConfigurationIsRejectedBeforeTrackAllocation) {
 for(double value:{double(NAN),double(INFINITY),double(-INFINITY),0.}) {
 MPPIParams p;p.dt=value;EXPECT_THROW(b::ControlCore{p},std::invalid_argument);
 b::NodeConfig c;c.control_rate=value;EXPECT_THROW((b::ControlCore{{},c}),std::invalid_argument);
 c={};c.k_accel=value;EXPECT_THROW((b::ControlCore{{},c}),std::invalid_argument);
 c={};c.k_brake=value;EXPECT_THROW((b::ControlCore{{},c}),std::invalid_argument);
 }
 MPPIParams p;p.speed_step=p.horizon+1;EXPECT_THROW(b::ControlCore{p},std::invalid_argument);
 p.speed_step=0;EXPECT_NO_THROW(b::ControlCore{p});
 p.speed_step=-1;EXPECT_NO_THROW(b::ControlCore{p});
 p={};p.horizon=0;EXPECT_THROW(b::ControlCore{p},std::invalid_argument);
 p={};p.samples=0;EXPECT_THROW(b::ControlCore{p},std::invalid_argument);
 b::NodeConfig c;c.grp_pair_w=NAN;EXPECT_THROW((b::ControlCore{{},c}),std::invalid_argument);
}

TEST(Control, TimestampedOdomLossStopsWhilePoseContinues) {
 MPPIParams p;p.samples=8;p.horizon=5;b::ControlCore c(p);Fixture f;ASSERT_TRUE(f.load(c));
 c.odometry(0.,0.);c.pose(10,0,1.57079632679,0.);ASSERT_TRUE(c.control(0.));
 c.pose(10,0,1.57079632679,1.);b::ControlTrace trace;auto out=c.control(1.,&trace);
 ASSERT_TRUE(out);EXPECT_TRUE(out->stop);EXPECT_DOUBLE_EQ(out->speed,0.);EXPECT_STREQ(trace.status,"stale_odom");
 c.odometry(0.,1.);EXPECT_FALSE(c.control(1.025)->stop);
}

TEST(Control, FailedResetPreservesLatchedObjects) {
 MPPIParams p;p.samples=8;p.horizon=5;b::ControlCore c(p);Fixture f;ASSERT_TRUE(f.load(c));
 c.pose(10,0,1.57079632679,0.);c.odometry(NAN,0.);ASSERT_TRUE(c.control(0.)->stop);
 c.published(0.,0.,.1);c.pose(10,0,1.57079632679,.1);c.tracked({},.1);c.odometry(.2,.1);
 EXPECT_FALSE(c.reset_explicit(.1));c.odometry(0.,.1);
 const auto track=c.geometry();const auto planner=c.planner();const auto group=c.group();const auto gen=c.generation();
 b::ControlCoreTestAccess::invalid_reset_params(c);
 EXPECT_FALSE(c.reset_explicit(.1));EXPECT_TRUE(c.faulted());
 EXPECT_EQ(c.geometry(),track);EXPECT_EQ(c.planner(),planner);EXPECT_EQ(c.group(),group);EXPECT_EQ(c.generation(),gen);
 EXPECT_TRUE(c.control(.125)->stop);
}

TEST(Control, ResetAfterWarmHistoryMatchesFreshSeededEngine) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.pp_fraction=.25;
 b::ControlCore used(p),fresh(p);Fixture f;ASSERT_TRUE(f.load(used));ASSERT_TRUE(f.load(fresh));
 std::vector<Obstacle> obs{{2.,2.3,-.15,.15,0.,0.}};
 for(int i=0;i<20;++i){double now=i*.025;used.pose(10,0,1.57079632679,now);used.odometry(1.,now);used.tracked(obs,now);auto out=used.control(now);ASSERT_TRUE(out);used.published(out->steer,out->speed,now);}
 ASSERT_FALSE(b::GroupPlannerTestAccess::snapshot(*used.group()).empty());
 used.odometry(NAN,.5);used.pose(10,0,1.57079632679,.5);ASSERT_TRUE(used.control(.5)->stop);used.published(0,0,.5);
 for(auto core:{&used,&fresh}){core->pose(10,0,1.57079632679,.525);core->odometry(0.,.525);core->tracked(obs,.525);core->published(0,0,.525);}
 ASSERT_TRUE(used.reset_explicit(.525));
 for(int i=0;i<5;++i){double now=.55+i*.025;auto a=used.control(now),b=fresh.control(now);ASSERT_TRUE(a);ASSERT_TRUE(b);
 EXPECT_DOUBLE_EQ(a->steer,b->steer);EXPECT_DOUBLE_EQ(a->speed,b->speed);EXPECT_EQ(a->stop,b->stop);
 EXPECT_EQ(b::GroupPlannerTestAccess::snapshot(*used.group()),b::GroupPlannerTestAccess::snapshot(*fresh.group()));
 used.published(a->steer,a->speed,now);fresh.published(b->steer,b->speed,now);}
}

TEST(Control, NonfiniteTrackedInputLatchesBeforePlanner) {
 for(double value:{double(NAN),double(INFINITY),double(-INFINITY)})for(int k=0;k<6;++k){
  MPPIParams p;p.samples=8;p.horizon=5;b::ControlCore c(p);Fixture f;ASSERT_TRUE(f.load(c));
  Obstacle o{2.,2.3,-.15,.15,0.,0.};double* fields[]={&o.s_start,&o.s_end,&o.d_lo,&o.d_hi,&o.vs,&o.vd};*fields[k]=value;
  c.pose(10,0,1.57,0);c.odometry(0.,0.);c.tracked({o},0.);
  auto out=c.control(0);ASSERT_TRUE(out);EXPECT_TRUE(out->stop);EXPECT_TRUE(c.faulted());
  EXPECT_DOUBLE_EQ(out->speed,0);EXPECT_DOUBLE_EQ(out->steer,0);
  c.published(0.,0.,0.);EXPECT_FALSE(c.reset_explicit(0.)); // rejected input is not a fresh valid heartbeat
  c.tracked({},.025);c.pose(10,0,1.57,.025);EXPECT_TRUE(c.control(.025)->stop);
 }
}

TEST(Control, RemainingInputAndConfigurationBoundaries) {
 // Check impossible products at the shared allocator, without allocating large buffers.
 using Batch=DenseArray<double,3>;
 const auto maximum=std::numeric_limits<std::size_t>::max();
 EXPECT_THROW((Batch({maximum,2,2})),std::length_error);
 EXPECT_THROW((Batch({maximum/2+1,2,1})),std::length_error);
 Batch empty({maximum,0,4});EXPECT_THROW(empty.at({0,0,0}),std::out_of_range);
 MPPIParams huge;huge.samples=std::numeric_limits<int>::max();huge.horizon=std::numeric_limits<int>::max();
 EXPECT_THROW((b::ControlCore(huge)),std::invalid_argument);
 Track dto{};EXPECT_THROW((b::GroupPlanner(dto,{})),std::invalid_argument);
 dto.n=1;dto.length=1;dto.spacing=1;dto.d_left={1};dto.d_right={1};
 EXPECT_THROW((b::GroupPlanner(dto,{})),std::invalid_argument);
 dto.kappa={0};EXPECT_NO_THROW((b::GroupPlanner(dto,{})));
 MPPIParams p;p.samples=8;p.horizon=5;
 for(int speed:{0,-1,-6,5}){p.speed_step=speed;EXPECT_NO_THROW((b::ControlCore(p)));}
 for(int speed:{-7,6}){p.speed_step=speed;EXPECT_THROW((b::ControlCore(p)),std::invalid_argument);}
 p.speed_step=1;
 for(double bad:{double(NAN),double(INFINITY),double(-INFINITY)}) {
  for(int field=0;field<5;++field){b::ControlCore c(p);Fixture f;
   Array* arrays[]={&f.x,&f.y,&f.v,&f.l,&f.r};(*arrays[field])[0]=bad;EXPECT_FALSE(f.load(c));EXPECT_EQ(c.geometry(),nullptr);
  }
  for(int field=0;field<4;++field){b::ControlCore c(p);Fixture f;ASSERT_TRUE(f.load(c));
   double state[]={10.,0.,1.57,0.};state[field]=bad;
   c.pose(state[0],state[1],state[2],0);c.odometry(state[3]);auto out=c.control(0);ASSERT_TRUE(out);EXPECT_TRUE(out->stop);EXPECT_TRUE(c.faulted());
  }
 }
 for(int field=0;field<5;++field){b::ControlCore c(p);Fixture f;Array* arrays[]={&f.x,&f.y,&f.v,&f.l,&f.r};arrays[field]->pop_back();EXPECT_FALSE(f.load(c));}
 b::ControlCore empty_core(p);EXPECT_FALSE(empty_core.waypoints({},{},{},{},{}));
 for(double bad:{0.,-.01,double(NAN),double(INFINITY)}) {
  auto q=p;q.margin_squeeze=1;q.squeeze_floor_d=bad;b::ControlCore c(q);Fixture f;EXPECT_FALSE(f.load(c));
 }
 for(double floor:{.05,.25}){auto q=p;q.margin_squeeze=1;q.squeeze_floor_d=floor;b::ControlCore c(q);Fixture f;EXPECT_TRUE(f.load(c));}
 b::NodeConfig cfg;cfg.shield_stuck_escape=true;cfg.shield_fix=1;EXPECT_THROW((b::ControlCore(p,cfg)),std::invalid_argument);
 for(int field=0;field<5;++field){cfg={};cfg.shield_stuck_escape=true;
  if(field==0)cfg.escape.speed_min=0.;if(field==1)cfg.escape.speed_min=.4;
  if(field==2)cfg.escape.speed=2.;if(field==3)cfg.escape.ttc_min=.5;if(field==4)cfg.escape.predict_s=0.;
  EXPECT_THROW((b::ControlCore(p,cfg)),std::invalid_argument);
 }
 cfg={};cfg.grp_merge=1;cfg.grp_ramp_k=1;cfg.grp_pair_w=.5;b::ControlCore valid(p,cfg);Fixture f;EXPECT_TRUE(f.load(valid));
}
