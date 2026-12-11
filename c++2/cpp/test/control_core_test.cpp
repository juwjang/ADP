#include "control_core.hpp"
#include "group_evaluator.hpp"
#include <gtest/gtest.h>
#include <cmath>
using namespace mppi_racer;
namespace mppi_racer::b {
struct ControlCoreTestAccess {
 static double target(const ControlCore& c){return c.steering_.target_angle();}
 static void evaluator(ControlCore& c,PlannerRuntime::GroupEvaluator fn) {
  c.planner_->bind_group_planner(*c.group_,std::move(fn));
 }
 static void planner(ControlCore& c,std::unique_ptr<PlannerRuntime> p){c.planner_=std::move(p);}
 static GroupPlanner& group(ControlCore& c){return *c.group_;}
};
struct GroupPlannerTestAccess {
 static Options options(const GroupPlanner& g){return g.p_;}
 static void remember(GroupPlanner& g,double s,double d,int side,double at){g.mem_.push_back({s,d,side,at});}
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
 for(int stage=0;stage<3;++stage)for(int fault=0;fault<5;++fault) {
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
TEST(Control, NewObstacleAllowsOneRechoice) {
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;
 const Obstacle a{6.0,6.3,-.3,0.,0.,0.},blocker{6.9,7.2,.1,1.4,0.,0.};   // the second one can only be passed on the right
 auto run=[&](double margin) {
  o.new_margin=margin;b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(4.,0.,2.,{a});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],1);}   // alone: picks the near left side and locks it
  return g.plan(4.05,0.,2.,{a,blocker});
 };
 auto locked=run(0.);ASSERT_TRUE(locked);ASSERT_EQ(locked->sides.size(),2u);
 EXPECT_EQ(locked->sides[0],1);                                             // off: the first stays locked left (zigzag plan)
 auto again=run(5.);ASSERT_TRUE(again);ASSERT_EQ(again->sides.size(),2u);
 EXPECT_EQ(again->sides[0],-1);EXPECT_EQ(again->sides[1],-1);                // on: re-chosen once when the newcomer joins
}
TEST(Control, RechoiceLooksAheadOfTheBody) {
 // left wall narrows 1.0 -> 0.4 after both obstacles (near s=8); at the obstacles themselves the left is cheaper
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array{1.0,1.0,0.4,1.0},Array(4,1.5));
 b::Options o;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.new_margin=5.;
 const Obstacle a{4.3,4.3+.3,-.3,0.,0.,0.},second{5.2,5.2+.3,-.3,0.,0.,0.};
 auto run=[&](double front) {
  o.new_front=front;b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(3.,0.,2.,{a});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],1);}
  return g.plan(3.05,0.,2.,{a,second});
 };
 auto here=run(0.);ASSERT_TRUE(here);ASSERT_EQ(here->sides.size(),2u);
 EXPECT_EQ(here->sides[0],1);EXPECT_EQ(here->sides[1],1);                    // wall at the path only: stays left
 auto ahead=run(1.5);ASSERT_TRUE(ahead);ASSERT_EQ(ahead->sides.size(),2u);
 EXPECT_EQ(ahead->sides[0],-1);EXPECT_EQ(ahead->sides[1],-1);                // wall ahead included: leaves the narrowing left
}
TEST(Control, RechoiceOnlyBeforeTheCarMoves) {
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.new_margin=5.;o.new_move=.1;
 const Obstacle a{6.0,6.3,-.3,0.,0.,0.},blocker{6.9,7.2,.1,1.4,0.,0.};
 auto run=[&](double d) {
  b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(4.,0.,2.,{a});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],1);}   // side chosen with the car at d=0
  return g.plan(4.05,d,2.,{a,blocker});
 };
 auto still=run(.02);ASSERT_TRUE(still);ASSERT_EQ(still->sides.size(),2u);
 EXPECT_EQ(still->sides[0],-1);EXPECT_EQ(still->sides[1],-1);                // barely moved: re-choose
 auto moved=run(.3);ASSERT_TRUE(moved);ASSERT_EQ(moved->sides.size(),2u);
 EXPECT_EQ(moved->sides[0],1);                                               // already 0.3 m to the left: keep the side
}
TEST(Control, CommittedSideIsKeptWhenTheOtherIsOutOfReach) {
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;
 const Obstacle seen{6.0,6.3,-.9,.3,0.,0.},grown{6.0,6.3,-1.05,.3,0.,0.};   // the box grows: the right gap drops below the target limit
 auto run=[&](int commit,double s0,double v) {
  o.commit=commit;b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(s0,-1.1,v,{seen});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],-1);}   // car is on the right: picks and locks the right side
  return g.plan(s0+.05,-1.1,v,{grown});
 };
 auto flip=run(0,5.2,3.);ASSERT_TRUE(flip);ASSERT_EQ(flip->sides.size(),1u);
 EXPECT_EQ(flip->sides[0],1);                                // off: flips to the left although it is 1.8 m away with 0.75 m to go
 auto keep=run(1,5.2,3.);ASSERT_TRUE(keep);ASSERT_EQ(keep->sides.size(),1u);
 EXPECT_EQ(keep->sides[0],-1);                               // on: keeps the right side
 EXPECT_NEAR(keep->knots_d[1],.5*(-1.05-1.5),1e-9);           // and aims at the middle of the remaining gap
 auto far=run(1,.5,1.);ASSERT_TRUE(far);ASSERT_EQ(far->sides.size(),1u);
 EXPECT_EQ(far->sides[0],1);                                 // far away and slow: the left is reachable, so it may still switch
}
TEST(Control, CommittedSideSurvivesTheCurvatureLimit) {
 // a tight left-hand circle (radius 1.3 m): the further inside the target, the higher the path curvature
 std::vector<double> xs,ys;const int n=24;const double r=1.3,two_pi=6.283185307179586;
 for(int i=0;i<n;++i){xs.push_back(r*std::cos(two_pi*i/n));ys.push_back(r*std::sin(two_pi*i/n));}
 TrackGeometry tr(Array(xs.begin(),xs.end()),Array(ys.begin(),ys.end()),Array(n,3.),Array(n,.9),Array(n,1.5));
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=6.;
 const Obstacle seen{2.0,2.3,-.4,-.25,0.,0.},grown{2.0,2.3,-.4,.05,0.,0.};   // the box grows to the inside: the left target moves inwards
 auto run=[&](int commit) {
  o.commit=commit;b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(.3,.1,3.,{seen});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],1);}   // the car is slightly left: picks and locks the inside
  return g.plan(1.25,.1,3.,{grown});
 };
 auto flip=run(1);ASSERT_TRUE(flip);ASSERT_EQ(flip->sides.size(),1u);
 EXPECT_EQ(flip->sides[0],-1);                               // level 1: the left path breaks the curvature limit, so it flips with 0.75 m to go
 auto keep=run(2);ASSERT_TRUE(keep);ASSERT_EQ(keep->sides.size(),1u);
 EXPECT_EQ(keep->sides[0],1);                                // level 2: the right is out of reach, so the left is kept
}
TEST(Control, NoFarSwitchToATighterSideOnceHalfway) {
 const Obstacle a{8.0,8.3,-.1,.1,0.,0.},later{10.5,10.8,-1.4,-.2,0.,0.};   // the later one can only be passed on the left
 auto run=[&](double left_wall,double prog,double d2) {
  TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,left_wall),Array(4,1.5));
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.switch_prog=prog;
  b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(4.,-.3,3.,{a});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],-1);}   // picks the roomy right side, target about -0.5
  return g.plan(4.05,d2,3.,{a,later});
 };
 // left wall at 0.7: the left of the first obstacle is tighter (clearance 0.145) than the right (0.25)
 auto off=run(.7,0.,-.45);ASSERT_TRUE(off);ASSERT_EQ(off->sides.size(),2u);
 EXPECT_EQ(off->sides[0],1);                                 // off: switches the first obstacle to the tight left by cost alone
 auto on=run(.7,.5,-.45);ASSERT_TRUE(on);ASSERT_EQ(on->sides.size(),2u);
 EXPECT_EQ(on->sides[0],-1);                                 // on: 73% of the way to the right target and the left is tighter, keep right
 auto early=run(.7,.5,-.32);ASSERT_TRUE(early);ASSERT_EQ(early->sides.size(),2u);
 EXPECT_EQ(early->sides[0],1);                               // on, only 10% of the way: switching stays allowed
 auto roomy=run(1.5,.5,-.45);ASSERT_TRUE(roomy);ASSERT_EQ(roomy->sides.size(),2u);
 EXPECT_EQ(roomy->sides[0],1);                               // on, but the left is as roomy as the right: switching stays allowed
}
TEST(Control, MergedTargetStopsAtTheMiddleOfANarrowGap) {
 // the left wall closes in towards s=8: the second obstacle has a narrower gap on the left than the first
 const Obstacle a{6.0,6.3,-.2,0.,0.,0.},b{7.4,7.7,-.2,0.,0.,0.};
 auto run=[&](double wall,int cap) {
  TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array{1.5,1.5,wall,1.5},Array(4,1.5));
  b::Options o;o.half_width=.155;o.merge=1;o.merge_cap=cap;o.force_side=1;o.range=12.;
  b::GroupPlanner g(tr.data(),o);return g.plan(4.,.405,2.,{a,b});
 };
 auto off=run(.6,0);ASSERT_TRUE(off);ASSERT_EQ(off->knots_d.size(),6u);
 EXPECT_NEAR(off->knots_d[2],.405,1e-9);EXPECT_NEAR(off->knots_d[4],.405,1e-9);   // off: one target for both, past the middle of the second gap
 auto on=run(.6,1);ASSERT_TRUE(on);ASSERT_EQ(on->knots_d.size(),6u);
 EXPECT_NEAR(on->knots_d[2],.405,1e-9);                                          // on: the first obstacle is unchanged
 EXPECT_LT(on->knots_d[4],.37);EXPECT_GT(on->knots_d[4],.2);                     // the second one is passed in the middle of its own gap
 auto wide=run(1.5,1);ASSERT_TRUE(wide);ASSERT_EQ(wide->knots_d.size(),6u);
 EXPECT_NEAR(wide->knots_d[4],.405,1e-9);                                        // on, roomy gap: still merged
}
TEST(Control, WaitsAtTheStartUntilPerceptionIsAlive) {
 MPPIParams p;p.samples=64;p.horizon=10;
 const std::vector<std::array<double,4>> none;
 auto make=[&](double wait,bool raw) {
  b::NodeConfig n;n.start_wait_s=wait;n.raw_obstacles=raw;n.raw_confirm_frames=3;
  return std::make_unique<b::ControlCore>(p,n);
 };
 Fixture f;
 auto ready=[&](b::ControlCore& c,double t){c.pose(10,0,1.57079632679,t);c.odometry(0);};
 {auto c=make(0.,true);ASSERT_TRUE(f.load(*c));ready(*c,0);
  auto go=c->control(0);ASSERT_TRUE(go);EXPECT_FALSE(go->stop);}                 // off: drives at once, as before
 {auto c=make(2.,true);ASSERT_TRUE(f.load(*c));ready(*c,0);
  auto hold=c->control(0);ASSERT_TRUE(hold);EXPECT_TRUE(hold->stop);EXPECT_DOUBLE_EQ(hold->speed,0);   // no perception yet: stays put
  c->raw(.025,none);c->raw(.05,none);ready(*c,.05);
  EXPECT_TRUE(c->control(.05)->stop);                                            // two frames: an obstacle could not be confirmed yet
  c->raw(.075,none);ready(*c,.075);
  EXPECT_FALSE(c->control(.075)->stop);                                          // third frame (empty messages count): go
  ready(*c,.1);EXPECT_FALSE(c->control(.1)->stop);}
 {auto c=make(.5,true);ASSERT_TRUE(f.load(*c));ready(*c,0);
  EXPECT_TRUE(c->control(0)->stop);ready(*c,.4);EXPECT_TRUE(c->control(.4)->stop);
  ready(*c,.5);EXPECT_FALSE(c->control(.5)->stop);}                              // perception never comes: go after the limit
 {auto c=make(2.,false);ASSERT_TRUE(f.load(*c));ready(*c,0);
  EXPECT_TRUE(c->control(0)->stop);c->tracked({});ready(*c,.025);
  EXPECT_FALSE(c->control(.025)->stop);}                                         // without raw detections one tracked message is enough
}
struct ShieldPlanner:PlannerRuntime {
 double ttc;bool shield;
 explicit ShieldPlanner(double t,bool s=true):ttc(t),shield(s){}
 void bind_group_planner(mppi_racer::GroupPlanner&,GroupEvaluator)override{}
 std::optional<int> current_idx()const override{return 0;}
 double speed_profile(int)const override{return 1;}
 void apply_speed_profile(PreparedSpeedProfile)override{}
 MPPIResult step(const State&,const std::vector<Obstacle>&,bool,std::optional<double>,Profile*)override{
  MPPIResult r{};r.steer=0;r.accel=0;r.speed=6;r.min_ttc=ttc;r.shield=shield;r.traj={{0,0,0,6},{0,0,0,6}};return r;
 }
};
TEST(Control, ShieldSlowsOnlyAsMuchAsTheMarginIsShort) {
 MPPIParams p;p.samples=8;p.horizon=5;p.shield_speed=1.5;p.ttc_floor=.5;
 auto speed=[&](int prop,double ttc,double v,bool roomy) {
  b::NodeConfig n;n.shield_prop=prop;
  b::ControlCore c(p,n);Fixture f;EXPECT_TRUE(f.load(c));
  if(roomy)EXPECT_TRUE(b::ControlCoreTestAccess::group(c).plan(0.,0.,5.,{{5.0,5.3,-.15,.15,0.,0.}}));   // one obstacle with plenty of room on both sides
  b::ControlCoreTestAccess::planner(c,std::make_unique<ShieldPlanner>(ttc));
  c.pose(10,0,1.57079632679,0);c.odometry(v);
  auto out=c.control(0);EXPECT_TRUE(out);return out?out->speed:NAN;
 };
 EXPECT_DOUBLE_EQ(speed(0,.35,5.,true),1.5);     // off: always down to the shield speed
 EXPECT_NEAR(speed(1,.35,5.,true),3.5,1e-9);     // on, roomy pass: 0.35 s of a 0.5 s margin -> 70% of the current speed restores it
 EXPECT_DOUBLE_EQ(speed(1,.1,5.,true),1.5);      // on, far too short: not below the shield speed
 EXPECT_DOUBLE_EQ(speed(1,0.,5.,true),1.5);
 EXPECT_DOUBLE_EQ(speed(1,.35,1.,true),1.);      // on, already slow: unchanged behaviour
 EXPECT_DOUBLE_EQ(speed(1,.35,5.,false),1.5);    // on, but no roomy plan: the full shield, as before
}
TEST(Control, TightPassesKeepTheOriginalShield) {
 MPPIParams p;p.samples=8;p.horizon=5;p.shield_speed=1.5;p.ttc_floor=.35;   // MPPI trips its own shield only below 0.35 s
 auto speed=[&](double tight_floor,double ttc,bool roomy) {
  b::NodeConfig n;n.shield_prop=1;n.shield_tight_floor=tight_floor;
  b::ControlCore c(p,n);Fixture f;EXPECT_TRUE(f.load(c));
  if(roomy)EXPECT_TRUE(b::ControlCoreTestAccess::group(c).plan(0.,0.,5.,{{5.0,5.3,-.15,.15,0.,0.}}));
  else EXPECT_TRUE(b::ControlCoreTestAccess::group(c).plan(0.,0.,5.,{{5.0,5.3,-1.6,1.45,0.,0.}}));    // nearly wall to wall: only a squeezed pass on the left (0.12 m each side)
  b::ControlCoreTestAccess::planner(c,std::make_unique<ShieldPlanner>(ttc,ttc<.35));
  c.pose(10,0,1.57079632679,0);c.odometry(5.);
  auto out=c.control(0);EXPECT_TRUE(out);return out?out->speed:NAN;
 };
 EXPECT_GT(speed(.5,.45,true),3.);               // roomy, 0.45 s: above the lowered threshold, no shield at all
 EXPECT_NEAR(speed(.5,.28,true),4.,1e-9);        // roomy, 0.28 s: slowed in proportion to the lowered threshold (5 * 0.28/0.35)
 EXPECT_GT(speed(0.,.45,false),3.);              // option off: a tight pass also uses the lowered threshold
 EXPECT_DOUBLE_EQ(speed(.5,.45,false),1.5);      // option on, tight pass: original threshold and full shield speed
 EXPECT_DOUBLE_EQ(speed(.5,.28,false),1.5);
}
struct SlowShieldPlanner:PlannerRuntime {
 double plan_v;
 explicit SlowShieldPlanner(double v):plan_v(v){}
 void bind_group_planner(mppi_racer::GroupPlanner&,GroupEvaluator)override{}
 std::optional<int> current_idx()const override{return 0;}
 double speed_profile(int)const override{return 1;}
 void apply_speed_profile(PreparedSpeedProfile)override{}
 MPPIResult step(const State&,const std::vector<Obstacle>&,bool,std::optional<double>,Profile*)override{
  MPPIResult r{};r.steer=0;r.accel=0;r.speed=plan_v;r.min_ttc=.2;r.shield=true;r.traj={{0,0,0,plan_v},{0,0,0,plan_v}};return r;
 }
};
TEST(Control, ShieldKeepsTheShieldSpeedInsteadOfDecaying) {
 MPPIParams p;p.samples=8;p.horizon=5;p.shield_speed=1.5;
 auto speed=[&](int hold,double v,double plan_v) {
  b::NodeConfig n;n.shield_hold=hold;
  b::ControlCore c(p,n);Fixture f;EXPECT_TRUE(f.load(c));
  b::ControlCoreTestAccess::planner(c,std::make_unique<SlowShieldPlanner>(plan_v));
  c.pose(10,0,1.57079632679,0);c.odometry(v);
  auto out=c.control(0);EXPECT_TRUE(out);return out?out->speed:NAN;
 };
 EXPECT_DOUBLE_EQ(speed(0,.6,3.),.6);            // off: once below the shield speed the command follows the car down
 EXPECT_DOUBLE_EQ(speed(1,.6,3.),1.5);           // on: the plan wants to go on, so the shield speed is kept
 EXPECT_DOUBLE_EQ(speed(1,.6,.3),.6);            // on, but the plan itself wants to be slow: unchanged
 EXPECT_DOUBLE_EQ(speed(1,4.,3.),1.5);           // on, faster than the shield speed: braked to it as before
 EXPECT_DOUBLE_EQ(speed(0,4.,3.),1.5);
}
TEST(Control, ClipThreeDelaysTheRampPastANarrowWall) {
 // a left-hand circle of radius 10 m; the left wall narrows to 0.45 m at waypoint 20 (s~20) and is 1.5 m elsewhere
 std::vector<double> xs,ys;const int n=63;const double two_pi=6.283185307179586;
 for(int i=0;i<n;++i){xs.push_back(10*std::cos(two_pi*i/n));ys.push_back(10*std::sin(two_pi*i/n));}
 Array left(n,1.5);left[20]=.45;
 TrackGeometry tr(Array(xs.begin(),xs.end()),Array(ys.begin(),ys.end()),Array(n,3.),left,Array(n,1.5));
 const double s20=20*tr.data().spacing*tr.data().n/n;
 auto run=[&](int clip) {
  b::Options o;o.half_width=.155;o.range=12.;o.force_side=1;o.clip=clip;
  b::GroupPlanner g(tr.data(),o);return g.plan(s20-3.,0.,8.,{{s20+2.,s20+2.3,-.2,0.,0.,0.}});
 };
 auto off=run(0);ASSERT_TRUE(off);ASSERT_EQ(off->sides.size(),1u);EXPECT_EQ(off->sides[0],1);
 ASSERT_EQ(off->knots_s.size(),4u);                          // off: car, obstacle start, obstacle end, release
 auto on=run(3);ASSERT_TRUE(on);ASSERT_EQ(on->sides.size(),1u);EXPECT_EQ(on->sides[0],1);
 ASSERT_EQ(on->knots_s.size(),5u);                           // on: the ramp gets its own later start knot
 // the earliest wall-free start is ~1 m ahead; clip=2 would not delay it at all because of its speed limit at 8 m/s
 EXPECT_GT(on->knots_s[1],.5);EXPECT_LT(on->knots_s[1],off->knots_s[1]);
 EXPECT_DOUBLE_EQ(on->knots_d[1],0.);                        // it holds the car's d until then
 EXPECT_DOUBLE_EQ(on->knots_d[2],off->knots_d[1]);           // and the target itself is unchanged
 auto wide=[&]() {
  b::Options o;o.half_width=.155;o.range=12.;o.force_side=1;o.clip=3;
  TrackGeometry t2(Array(xs.begin(),xs.end()),Array(ys.begin(),ys.end()),Array(n,3.),Array(n,1.5),Array(n,1.5));
  b::GroupPlanner g(t2.data(),o);return g.plan(s20-3.,0.,8.,{{s20+2.,s20+2.3,-.2,0.,0.,0.}});
 }();
 ASSERT_TRUE(wide);EXPECT_EQ(wide->knots_s.size(),4u);      // on, nothing to cut: same as off
}
TEST(Control, ClipFourOnlyCountsTheWallTheRampMovesToward) {
 // a left-hand circle of radius 10 m (as in ClipThreeDelaysTheRampPastANarrowWall)
 std::vector<double> xs,ys;const int n=63;const double two_pi=6.283185307179586;
 for(int i=0;i<n;++i){xs.push_back(10*std::cos(two_pi*i/n));ys.push_back(10*std::sin(two_pi*i/n));}
 const auto make=[&](const Array& left,const Array& right){return TrackGeometry(Array(xs.begin(),xs.end()),Array(ys.begin(),ys.end()),Array(n,3.),left,right);};
 // the right wall narrows to 0.5 m at waypoint 20, where the car (d=-0.3) is already inside its 0.1 m margin
 Array right(n,1.5);right[20]=.5;
 TrackGeometry tr=make(Array(n,1.5),right);
 const double s20=20*tr.data().spacing*tr.data().n/n;
 auto run=[&](const TrackGeometry& t,int clip,double cs,double cd,const Obstacle& o) {
  b::Options p;p.half_width=.155;p.range=12.;p.force_side=1;p.clip=clip;
  b::GroupPlanner g(t.data(),p);return g.plan(cs,cd,8.,{o});
 };
 const Obstacle ahead{s20+4.,s20+4.3,-.2,0.,0.,0.};   // passed on the left: the ramp moves away from the right wall
 auto off=run(tr,0,s20-.3,-.3,ahead);ASSERT_TRUE(off);ASSERT_EQ(off->sides.size(),1u);EXPECT_EQ(off->sides[0],1);
 ASSERT_EQ(off->knots_s.size(),4u);
 auto three=run(tr,3,s20-.3,-.3,ahead);ASSERT_TRUE(three);
 EXPECT_EQ(three->knots_s.size(),5u);                        // clip=3 counts the right wall the car is leaving and delays the start
 auto four=run(tr,4,s20-.3,-.3,ahead);ASSERT_TRUE(four);ASSERT_EQ(four->sides.size(),1u);EXPECT_EQ(four->sides[0],1);
 ASSERT_EQ(four->knots_s.size(),4u);                         // clip=4: the ramp moves away from that wall, so no delay
 for(std::size_t i=0;i<4;++i){EXPECT_DOUBLE_EQ(four->knots_s[i],off->knots_s[i]);EXPECT_DOUBLE_EQ(four->knots_d[i],off->knots_d[i]);}
 // the wall the ramp moves toward still delays it, as with clip=3 (the narrow left wall of ClipThreeDelaysTheRampPastANarrowWall)
 Array left(n,1.5);left[20]=.45;
 TrackGeometry narrow=make(left,Array(n,1.5));
 const Obstacle later{s20+2.,s20+2.3,-.2,0.,0.,0.};
 auto t3=run(narrow,3,s20-3.,0.,later),t4=run(narrow,4,s20-3.,0.,later);ASSERT_TRUE(t3);ASSERT_TRUE(t4);
 ASSERT_EQ(t3->knots_s.size(),5u);ASSERT_EQ(t4->knots_s.size(),5u);
 for(std::size_t i=0;i<5;++i){EXPECT_DOUBLE_EQ(t4->knots_s[i],t3->knots_s[i]);EXPECT_DOUBLE_EQ(t4->knots_d[i],t3->knots_d[i]);}
}
TEST(Control, CurvatureLimitIsAPenaltyUpToTheHardLimit) {
 // a left-hand circle of radius 1 m (curvature 1.0): passing further inside means a tighter path
 std::vector<double> xs,ys;const int n=24;const double two_pi=6.283185307179586;
 for(int i=0;i<n;++i){xs.push_back(std::cos(two_pi*i/n));ys.push_back(std::sin(two_pi*i/n));}
 TrackGeometry tr(Array(xs.begin(),xs.end()),Array(ys.begin(),ys.end()),Array(n,3.),Array(n,.9),Array(n,1.5));
 auto run=[&](int soft,double d_hi) {
  b::Options o;o.half_width=.155;o.range=6.;o.kappa_soft=soft;
  b::GroupPlanner g(tr.data(),o);return g.plan(.3,0.,2.,{{2.0,2.3,d_hi-.2,d_hi,0.,0.}});
 };
 // obstacle just right of the line: passing left needs d=+0.155 only (curvature 1.18), passing right needs d=-0.855
 auto off=run(0,-.25);ASSERT_TRUE(off);ASSERT_EQ(off->sides.size(),1u);
 EXPECT_EQ(off->sides[0],-1);                                // off: the short way round is thrown out for 1.18 > 1.1
 auto on=run(1,-.25);ASSERT_TRUE(on);ASSERT_EQ(on->sides.size(),1u);
 EXPECT_EQ(on->sides[0],1);                                  // on: below the hard limit 1.35, so it is allowed and wins
 EXPECT_GT(on->cost,.155);                                   // with a penalty on top of the lateral move
 // obstacle on the line: passing left needs d=+0.405 (curvature 1.68), beyond what the car can turn
 auto hard=run(1,0.);ASSERT_TRUE(hard);ASSERT_EQ(hard->sides.size(),1u);
 EXPECT_EQ(hard->sides[0],-1);                               // on: still thrown out above the hard limit
}
TEST(Control, ReachGradeIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(double bad:{-1.,1.,std::nan("")}){b::NodeConfig n;n.grp_reach_grade=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 b::NodeConfig n;n.grp_reach_grade=.3;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).reach_grade,.3);
}
TEST(Control, BetweenFitIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_between_fit=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 b::NodeConfig n;n.grp_between_fit=1;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).between_fit,1);
}
TEST(Control, MergeStageIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_merge_stage=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 b::NodeConfig n;n.grp_merge_stage=1;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).merge_stage,1);
}
TEST(Control, MergeStageRampsToTheBoxThatSetsTheTarget) {
 // two boxes passed on the right, the second one reaching further right: the shift to its target ends before the
 // second box, and the first box still keeps its own target along the longer ramp.
 TrackGeometry tr({0,40,40,0},{0,0,40,40},Array(4,0.),Array(4,2.),Array(4,2.));
 b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.clip=4;
 const std::vector<Obstacle> two{{8.0,8.3,-.1,.4,0.,0.},{9.6,9.9,-.6,1.5,0.,0.}};
 b::GroupPlanner plain(tr.data(),o);auto a=plain.plan(1.,.3,3.,two);ASSERT_TRUE(a);
 o.merge_stage=1;b::GroupPlanner staged(tr.data(),o);auto s=staged.plan(1.,.3,3.,two);ASSERT_TRUE(s);
 ASSERT_EQ(a->sides.size(),2u);ASSERT_EQ(s->sides.size(),2u);
 EXPECT_EQ(a->sides[0],-1);EXPECT_EQ(a->sides[1],-1);EXPECT_EQ(s->sides[0],-1);EXPECT_EQ(s->sides[1],-1);
 auto first_full=[](const auto& g){double dmin=g.knots_d[0];for(double d:g.knots_d)dmin=std::min(dmin,d);
  for(std::size_t k=0;k<g.knots_s.size();++k)if(g.knots_d[k]<=dmin+1e-9)return double(g.knots_s[k]);return std::numeric_limits<double>::quiet_NaN();};
 EXPECT_NEAR(first_full(*a),8.0-1.-.3,1e-6);   // plain: the run target is reached before the first box
 EXPECT_NEAR(first_full(*s),9.6-1.-.3,1e-6);   // staged: before the box that sets it
 const double own=-.1-.155;   // the first box's right side target is at most this
 auto d_at=[&](const auto& g,double x){for(std::size_t k=1;k<g.knots_s.size();++k)if(x<=g.knots_s[k]){
   double f=(x-g.knots_s[k-1])/std::max(g.knots_s[k]-g.knots_s[k-1],1e-9);return g.knots_d[k-1]+(g.knots_d[k]-g.knots_d[k-1])*.5*(1-std::cos(std::acos(-1.)*f));}
  return g.knots_d.back();};
 for(double x=7.;x<=7.3+1e-9;x+=.05)EXPECT_LT(d_at(*s,x),own) << x;
 // staged ramp is gentler: no more cost than the plain one
 EXPECT_LE(s->cost,a->cost+1e-9);
}
TEST(Control, GeoGradeIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(double bad:{-1.,1.,std::nan("")}){b::NodeConfig n;n.grp_geo_grade=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 b::NodeConfig n;n.grp_geo_grade=.25;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).geo_grade,.25);
}
TEST(Control, PlanGivesTheSpeedItsShiftsCanBeDrivenAt) {
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
 b::Options o;o.half_width=.155;o.range=12.;
 // the first obstacle can only be passed on the left, the second one 1.7 m behind it only on the right
 const std::vector<Obstacle> zig{{4.0,4.3,-1.4,.1,0.,0.},{6.0,6.3,-.1,1.4,0.,0.}};
 b::GroupPlanner g(tr.data(),o);
 EXPECT_TRUE(std::isinf(g.speed_allow()));                   // no plan: no limit
 auto far=g.plan(1.,.4,3.,zig);ASSERT_TRUE(far);ASSERT_EQ(far->sides.size(),2u);
 EXPECT_EQ(far->sides[0],1);EXPECT_EQ(far->sides[1],-1);
 // crossing 1.01 m in 1.1 m can be driven at 1.21 m/s; it starts 3.6 m ahead, so 5.5 m/s is still fine now
 EXPECT_NEAR(g.speed_allow(),5.50,.05);
 auto near=g.plan(3.,.5,3.,zig);ASSERT_TRUE(near);
 EXPECT_NEAR(g.speed_allow(),3.78,.05);                      // 1.6 m before the crossing
 const std::vector<Obstacle> one{{6.0,6.3,-.15,.15,0.,0.}};
 b::GroupPlanner h(tr.data(),o);ASSERT_TRUE(h.plan(1.,0.,3.,one));
 EXPECT_GT(h.speed_allow(),6.);                              // a gentle shift over 4.7 m: no practical limit
}
// ForgetPlanDropsTheLastPlanOnly 시험은 장주원 담당
TEST(Control, ForgetPlanDropsTheLastPlanOnly) {
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
 b::Options o;o.half_width=.155;o.range=12.;
 const std::vector<Obstacle> zig{{4.0,4.3,-1.4,.1,0.,0.},{6.0,6.3,-.1,1.4,0.,0.}};
 b::GroupPlanner g(tr.data(),o);
 auto near=g.plan(3.,.5,3.,zig);ASSERT_TRUE(near);ASSERT_TRUE(std::isfinite(g.speed_allow()));
 g.forget_plan();
 EXPECT_FALSE(g.last_plan().has_value());EXPECT_TRUE(std::isinf(g.speed_allow()));
 EXPECT_FALSE(g.tight_next().has_value());EXPECT_FALSE(g.roomy());
 auto again=g.plan(3.,.5,3.,zig);ASSERT_TRUE(again);EXPECT_EQ(again->sides,near->sides);   // the sides are remembered
}
struct CruisePlanner:PlannerRuntime {
 void bind_group_planner(mppi_racer::GroupPlanner&,GroupEvaluator)override{}
 std::optional<int> current_idx()const override{return 0;}
 double speed_profile(int)const override{return 1;}
 void apply_speed_profile(PreparedSpeedProfile)override{}
 MPPIResult step(const State&,const std::vector<Obstacle>&,bool,std::optional<double>,Profile*)override{
  MPPIResult r{};r.steer=0;r.accel=0;r.speed=6;r.min_ttc=INFINITY;r.shield=false;r.traj={{0,0,0,6},{0,0,0,6}};return r;
 }
};
TEST(Control, SpeedCommandFollowsWhatThePlanCanBeDrivenAt) {
 MPPIParams p;p.samples=8;p.horizon=5;p.shield_speed=1.5;p.ttc_floor=.5;
 // on the test circle (walls 2 m): first obstacle left only, second one right only, 1.7 m apart
 const std::vector<Obstacle> zig{{5.0,5.3,-1.9,.1,0.,0.},{7.0,7.3,-.1,1.9,0.,0.}};
 auto speed=[&](int on,bool shield,double plan_s) {
  b::NodeConfig n;n.plan_speed=on;n.shield_prop=1;
  b::ControlCore c(p,n);Fixture f;EXPECT_TRUE(f.load(c));
  EXPECT_TRUE(b::ControlCoreTestAccess::group(c).plan(plan_s,.5,5.,zig));
  if(shield)b::ControlCoreTestAccess::planner(c,std::make_unique<ShieldPlanner>(.2));
  else b::ControlCoreTestAccess::planner(c,std::make_unique<CruisePlanner>());
  c.pose(10,0,1.57079632679,0);c.odometry(5.);
  auto out=c.control(0);EXPECT_TRUE(out);return out?out->speed:NAN;
 };
 EXPECT_GT(speed(0,false,3.),4.9);               // off: cruising at 5 m/s although the crossing is 2.6 m ahead
 EXPECT_NEAR(speed(1,false,3.),4.72,.05);        // on: not faster than can still be braked down for the crossing
 EXPECT_GT(speed(1,false,0.),4.9);               // on, crossing 5.6 m ahead: no limit yet
 EXPECT_NEAR(speed(0,true,3.),2.,1e-9);          // off, shield on a roomy plan: the proportional shield speed (5 * 0.2/0.5)
 EXPECT_NEAR(speed(1,true,3.),4.72,.05);         // on, shield on a roomy plan: the speed the plan can be driven at
}
TEST(Control, TightWallIsAcceptedOnlyWithoutZigzagOrCrossing) {
 // the right wall is narrow (0.85) beside the first obstacle: both-right passes it with 0.05 m, the zigzag is roomy
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array{1.5,.85,1.5,1.5});
 const Obstacle a{4.0,4.3,.10,1.40,0.,0.},b{6.3,6.6,-.24,-.23,0.,0.};   // a: right only; b: left or right
 auto run=[&](double tight,double d0) {
  b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.tight_thr=tight;
  b::GroupPlanner g(tr.data(),o);return g.plan(1.,d0,3.,{a,b});
 };
 auto off=run(0.,-.2);ASSERT_TRUE(off);ASSERT_EQ(off->sides.size(),2u);
 EXPECT_EQ(off->sides[0],-1);EXPECT_EQ(off->sides[1],1);    // off: the tight both-right loses to the zigzag
 auto on=run(.01,-.2);ASSERT_TRUE(on);ASSERT_EQ(on->sides.size(),2u);
 EXPECT_EQ(on->sides[0],-1);EXPECT_EQ(on->sides[1],-1);     // on: the car is already right of the first one, so both right
 auto cross=run(.01,.9);auto cross_off=run(0.,.9);ASSERT_TRUE(cross);ASSERT_TRUE(cross_off);
 EXPECT_EQ(cross->sides,cross_off->sides);                   // on, but the car would have to cross in front of the first one: unchanged
}
TEST(Control, RoomyMarginHoldsOnlyARoomySide) {
 const Obstacle a{8.0,8.3,-.1,.1,0.,0.},later{10.5,10.8,-1.4,-.2,0.,0.};   // the later one can only be passed on the left
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,.7),Array(4,1.5));   // left of the first obstacle: clearance 0.145 (tight)
 // held right (roomy): the later obstacle makes the right-left zigzag dearer than left-left
 auto held_roomy=[&](double roomy) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.roomy_margin=roomy;
  b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(4.,-.3,3.,{a});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],-1);}
  return g.plan(4.05,-.45,3.,{a,later});
 };
 auto off=held_roomy(0.);ASSERT_TRUE(off);ASSERT_EQ(off->sides.size(),2u);
 EXPECT_EQ(off->sides[0],1);                                 // off: leaves the roomy right by cost alone
 auto on=held_roomy(9.);ASSERT_TRUE(on);ASSERT_EQ(on->sides.size(),2u);
 EXPECT_EQ(on->sides[0],-1);                                 // on: the held side is roomy, so a small gain does not switch it
 // held left (tight, remembered): the roomy right is cheaper by about 4
 auto held_tight=[&](double roomy,double margin) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.w_clear=30.;o.roomy_margin=roomy;o.switch_margin=margin;
  b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,8.15,0.,1,.3);
  return g.plan(4.,-.45,3.,{a});
 };
 auto plain=held_tight(0.,9.);ASSERT_TRUE(plain);EXPECT_EQ(plain->sides[0],1);    // a plain margin of 9 would keep the tight left
 auto tight=held_tight(9.,2.);ASSERT_TRUE(tight);EXPECT_EQ(tight->sides[0],-1);   // on: the held side is tight, so the usual margin applies
}
TEST(Control, CommitFitDropsALockedSideTheCarCannotPass) {
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
 const Obstacle seen{6.0,6.3,-.9,.3,0.,0.};
 auto run=[&](int fit,double grown_lo) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.commit=1;o.commit_fit=fit;
  b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(5.2,-1.1,3.,{seen});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],-1);}   // the car is on the right: picks and locks the right side
  return g.plan(5.25,-1.1,3.,{Obstacle{6.0,6.3,grown_lo,.3,0.,0.}});
 };
 auto kept=run(0,-1.3);ASSERT_TRUE(kept);ASSERT_EQ(kept->sides.size(),1u);
 EXPECT_EQ(kept->sides[0],-1);                               // off: keeps a 0.2 m gap the 0.31 m wide car cannot pass
 auto fits=run(1,-1.05);ASSERT_TRUE(fits);ASSERT_EQ(fits->sides.size(),1u);
 EXPECT_EQ(fits->sides[0],-1);                               // on: a 0.45 m gap still fits the car, so it is kept as before
 EXPECT_NEAR(fits->knots_d[1],.5*(-1.05-1.5),1e-9);
 auto blocked=run(1,-1.3);ASSERT_TRUE(blocked);ASSERT_EQ(blocked->sides.size(),1u);
 EXPECT_EQ(blocked->sides[0],1);                             // on: the right is blocked, so the left is taken although it is far
}
TEST(Control, SwitchHoldNeedsConsecutiveWins) {
 const Obstacle a{8.0,8.3,-.1,.1,0.,0.},later{10.5,10.8,-1.4,-.2,0.,0.};   // the later one can only be passed on the left
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,.7),Array(4,1.5));
 auto planner=[&](int hold) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.switch_hold=hold;
  return b::GroupPlanner(tr.data(),o);
 };
 {  // off: the first cycle in which left-left is cheaper switches at once
  auto g=planner(0);auto first=g.plan(4.,-.3,3.,{a});ASSERT_TRUE(first);EXPECT_EQ(first->sides[0],-1);
  auto next=g.plan(4.05,-.45,3.,{a,later});ASSERT_TRUE(next);ASSERT_EQ(next->sides.size(),2u);EXPECT_EQ(next->sides[0],1);
 }
 {  // hold 3: the right is kept for two cycles and the switch comes in the third
  auto g=planner(3);auto first=g.plan(4.,-.3,3.,{a});ASSERT_TRUE(first);EXPECT_EQ(first->sides[0],-1);
  auto c1=g.plan(4.05,-.45,3.,{a,later});ASSERT_TRUE(c1);ASSERT_EQ(c1->sides.size(),2u);EXPECT_EQ(c1->sides[0],-1);
  auto c2=g.plan(4.06,-.45,3.,{a,later});ASSERT_TRUE(c2);EXPECT_EQ(c2->sides[0],-1);
  auto c3=g.plan(4.07,-.45,3.,{a,later});ASSERT_TRUE(c3);EXPECT_EQ(c3->sides[0],1);
 }
 {  // hold 3: a cycle in which the switch does not win starts the count again
  auto g=planner(3);auto first=g.plan(4.,-.3,3.,{a});ASSERT_TRUE(first);EXPECT_EQ(first->sides[0],-1);
  auto c1=g.plan(4.05,-.45,3.,{a,later});ASSERT_TRUE(c1);EXPECT_EQ(c1->sides[0],-1);
  auto c2=g.plan(4.06,-.45,3.,{a,later});ASSERT_TRUE(c2);EXPECT_EQ(c2->sides[0],-1);
  auto gap=g.plan(4.07,-.45,3.,{a});ASSERT_TRUE(gap);EXPECT_EQ(gap->sides[0],-1);   // the later one is not seen: no reason to switch
  auto c3=g.plan(4.08,-.45,3.,{a,later});ASSERT_TRUE(c3);EXPECT_EQ(c3->sides[0],-1);
  auto c4=g.plan(4.09,-.45,3.,{a,later});ASSERT_TRUE(c4);EXPECT_EQ(c4->sides[0],-1);
  auto c5=g.plan(4.10,-.45,3.,{a,later});ASSERT_TRUE(c5);EXPECT_EQ(c5->sides[0],1);
 }
 {  // hold 3, but the held side is tight and the other one is roomier: switch at once
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.w_clear=30.;o.switch_hold=3;
  b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,8.15,0.,1,.3);
  auto now=g.plan(4.,-.45,3.,{a});ASSERT_TRUE(now);EXPECT_EQ(now->sides[0],-1);
 }
 {  // hold 3, held right-right: the first obstacle is equally roomy on both sides, the second is tight on the right: switch at once
  TrackGeometry wide({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
  const Obstacle first{8.0,8.3,-.1,.1,0.,0.},second{9.5,9.8,-.94,-.2,0.,0.};   // second: right clearance 0.125, left 0.25
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.switch_hold=3;
  b::GroupPlanner g(wide.data(),o);
  b::GroupPlannerTestAccess::remember(g,8.15,0.,-1,-.3);b::GroupPlannerTestAccess::remember(g,9.65,-.57,-1,-.3);
  auto now=g.plan(4.,-.3,3.,{first,second});ASSERT_TRUE(now);ASSERT_EQ(now->sides.size(),2u);
  EXPECT_EQ(now->sides[0],1);EXPECT_EQ(now->sides[1],1);
 }
}
TEST(Control, TightBodyNeedsTheCarClearOfTheFirstObstacle) {
 // as TightWallIsAcceptedOnlyWithoutZigzagOrCrossing: the right wall is narrow (0.85) beside the first obstacle
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array{1.5,.85,1.5,1.5});
 const Obstacle a{4.0,4.3,.10,1.40,0.,0.},b{6.3,6.6,-.24,-.23,0.,0.};   // a: right only; b: left or right
 auto run=[&](double tight,int body,double d0) {
  b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.tight_thr=tight;o.tight_body=body;
  b::GroupPlanner g(tr.data(),o);return g.plan(1.,d0,3.,{a,b});
 };
 // the car body is already right of the first obstacle (-0.2+0.155 <= 0.10): the tight both-right is still accepted
 auto clear=run(.01,1,-.2);ASSERT_TRUE(clear);ASSERT_EQ(clear->sides.size(),2u);
 EXPECT_EQ(clear->sides[0],-1);EXPECT_EQ(clear->sides[1],-1);
 // the car centre is right of the first obstacle centre (0.75), but its body overlaps the obstacle (0.2+0.155 > 0.10)
 auto centre=run(.01,0,.2),body=run(.01,1,.2),off=run(0.,0,.2);ASSERT_TRUE(centre);ASSERT_TRUE(body);ASSERT_TRUE(off);
 EXPECT_NE(centre->sides,off->sides);                        // centre rule: the tight run is accepted
 EXPECT_EQ(body->sides,off->sides);                          // body rule: the car still has to move into the tight gap, so as off
}
TEST(Control, PlanVrefCapsTheMppiReferenceSpeed) {
 // the test circle with a 6 m/s reference; one obstacle on the line 3.5 m ahead: the plan moves aside over about 3 m
 Fixture f;f.v=Array(60,6.);
 const std::vector<Obstacle> one{{6.5,6.8,-.3,.3,0.,0.}};
 auto run=[&](int vref,bool obstacles) {
  MPPIParams p;p.samples=256;p.horizon=30;p.lam=50.;p.grp_plan=1;p.shield_speed=1.5;p.w_speed=2.;p.plan_vref=vref;
  b::NodeConfig n;n.plan_speed=1;n.diagnostics=true;
  b::ControlCore c(p,n);EXPECT_TRUE(f.load(c));
  const double a=.3;c.pose(10*std::cos(a),10*std::sin(a),a+1.57079632679,0);c.odometry(5.);   // 3 m along
  if(obstacles)c.tracked(one);
  auto out=c.control(0);EXPECT_TRUE(out);
  return std::make_tuple(out?out->speed:NAN,out?out->steer:NAN,c.diagnostics().plan_vmin);
 };
 // the plan allows less than the 6 m/s reference: the MPPI plans with the capped reference and slows down in its own trajectory
 auto [s_off,st_off,v_off]=run(0,true);auto [s_on,st_on,v_on]=run(1,true);
 EXPECT_LT(v_on,v_off-.05);
 EXPECT_LE(s_on,s_off+1e-9);
 // no obstacles, no plan: no cap, the same command
 auto [s0,st0,v00]=run(0,false);auto [s1,st1,v01]=run(1,false);
 EXPECT_DOUBLE_EQ(s1,s0);EXPECT_DOUBLE_EQ(st1,st0);
}
TEST(Control, PlanVrefTwoCapsOnlyAboveTheAllowedSpeed) {
 // the scene of PlanVrefCapsTheMppiReferenceSpeed: one obstacle on the line 3.5 m ahead
 Fixture f;f.v=Array(60,6.);
 const std::vector<Obstacle> one{{6.5,6.8,-.3,.3,0.,0.}};
 auto run=[&](int vref,double speed) {
  MPPIParams p;p.samples=256;p.horizon=30;p.lam=50.;p.grp_plan=1;p.shield_speed=1.5;p.w_speed=2.;p.plan_vref=vref;
  b::NodeConfig n;n.plan_speed=1;n.diagnostics=true;
  b::ControlCore c(p,n);EXPECT_TRUE(f.load(c));
  const double a=.3;c.pose(10*std::cos(a),10*std::sin(a),a+1.57079632679,0);c.odometry(speed);
  c.tracked(one);
  auto out=c.control(0);EXPECT_TRUE(out);
  return std::make_tuple(out?out->speed:NAN,out?out->steer:NAN,c.diagnostics().plan_vmin);
 };
 // 5 m/s is above what the plan allows: 2 caps like 1
 auto [s1,st1,v1]=run(1,5.);auto [s2,st2,v2]=run(2,5.);
 EXPECT_DOUBLE_EQ(s2,s1);EXPECT_DOUBLE_EQ(st2,st1);EXPECT_DOUBLE_EQ(v2,v1);
 // at a standstill nothing to cap: 2 plans like 0 (1 would plan toward 1.5 m/s)
 auto [z0,zt0,zv0]=run(0,0.);auto [z2,zt2,zv2]=run(2,0.);
 EXPECT_DOUBLE_EQ(z2,z0);EXPECT_DOUBLE_EQ(zt2,zt0);EXPECT_DOUBLE_EQ(zv2,zv0);
}
TEST(Control, CommitThreeKeepsTheCombinationBeforeTheLockDistance) {
 // the circle of CommittedSideSurvivesTheCurvatureLimit, but the box grows while the obstacle is still 3.3 m ahead (beyond switch_lock)
 std::vector<double> xs,ys;const int n=24;const double r=1.3,two_pi=6.283185307179586;
 for(int i=0;i<n;++i){xs.push_back(r*std::cos(two_pi*i/n));ys.push_back(r*std::sin(two_pi*i/n));}
 TrackGeometry tr(Array(xs.begin(),xs.end()),Array(ys.begin(),ys.end()),Array(n,3.),Array(n,.9),Array(n,1.5));
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=6.;
 const Obstacle seen{2.0,2.3,-.4,-.25,0.,0.},grown{2.0,2.3,-.4,.05,0.,0.};   // the box grows to the inside: the left target moves inwards
 auto run=[&](int commit,double v) {
  o.commit=commit;b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(6.4,.1,v,{seen});EXPECT_TRUE(first);
  if(first){EXPECT_EQ(first->sides.size(),1u);EXPECT_EQ(first->sides[0],1);}   // the car is slightly left: picks and locks the inside
  return g.plan(6.85,.1,v,{grown});
 };
 auto two=run(2,4.);ASSERT_TRUE(two);ASSERT_EQ(two->sides.size(),1u);
 EXPECT_EQ(two->sides[0],-1);    // level 2 holds only inside the lock distance: it flips to a right side it cannot reach at 4 m/s
 auto three=run(3,4.);ASSERT_TRUE(three);ASSERT_EQ(three->sides.size(),1u);
 EXPECT_EQ(three->sides[0],1);   // level 3: the reach check alone decides, so the left is kept
 auto slow=run(3,1.);ASSERT_TRUE(slow);ASSERT_EQ(slow->sides.size(),1u);
 EXPECT_EQ(slow->sides[0],-1);   // slow: the right is within reach, so it may still switch
}
TEST(Control, LockBreakDropsAHeldZigzag) {
 // straight side of a 40 m square; the first box is locked on the left, then a box that leaves only its right side
 // comes into range 1 m behind it: inside the lock the held left side makes a zigzag far costlier than passing both on the right
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle first{3.0,3.3,-.25,-.05,0.,0.},block{4.3,4.4,-.2,.85,0.,0.};
 auto run=[&](double lock_break) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.lock_break=lock_break;
  b::GroupPlanner g(tr.data(),o);
  auto a=g.plan(0.,.1,2.,{first,block});EXPECT_TRUE(a);   // the second box is still out of range
  if(a){EXPECT_EQ(a->sides.size(),1u);EXPECT_EQ(a->sides[0],1);}   // the car is left of the box: picks and locks the left
  return g.plan(1.4,.1,2.,{first,block});
 };
 auto held=run(0.);ASSERT_TRUE(held);ASSERT_EQ(held->sides.size(),2u);
 EXPECT_EQ(held->sides[0],1);    // off: inside the lock the left is kept, then a 0.9 m jump to the right of the second box
 EXPECT_EQ(held->sides[1],-1);
 auto freed=run(1.);ASSERT_TRUE(freed);ASSERT_EQ(freed->sides.size(),2u);
 EXPECT_EQ(freed->sides[0],-1);  // on: the 0.9 m jump in 1 m is sharper than the car can steer, so the lock breaks for passing both on the right
 EXPECT_EQ(freed->sides[1],-1);
 EXPECT_LT(freed->cost+1.,held->cost);
}
TEST(Control, LockBreakKeepsAHeldSideWithoutAZigzag) {
 // one box locked on the left; the car then drifts right, so the right side becomes the cheaper one.
 // there is no side change to make, so the lock holds the left as before, however small lock_break is
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle box{3.0,3.3,-.25,-.05,0.,0.};
 for(double lock_break:{0.,.001}) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.lock_break=lock_break;
  b::GroupPlanner g(tr.data(),o);
  auto a=g.plan(0.,.1,2.,{box});ASSERT_TRUE(a);ASSERT_EQ(a->sides.size(),1u);EXPECT_EQ(a->sides[0],1);
  auto b=g.plan(1.4,-.3,2.,{box});ASSERT_TRUE(b);ASSERT_EQ(b->sides.size(),1u);
  EXPECT_EQ(b->sides[0],1);
 }
}
TEST(Control, FastProfileRevertsWhileObstaclesAreTracked) {
 // radius 10 m circle (kappa 0.1): the rule profile is min(7.4, sqrt(7/0.1)=8.4)=7.4 everywhere; the waypoints say 1 m/s
 MPPIParams p;p.samples=64;p.horizon=10;
 b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;
 b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 auto all=[&](double want){for(double v:c.geometry()->data().vx)if(std::abs(v-want)>1e-9)return false;return true;};
 auto tick=[&](double t){c.pose(10,0,1.57079632679,t);c.odometry(1);auto d=c.control(t);return d && !d->stop;};
 EXPECT_TRUE(all(7.4));
 ASSERT_TRUE(tick(0));EXPECT_TRUE(all(7.4));
 c.tracked({{2,2.3,-.15,.15,0,0}});ASSERT_TRUE(tick(.025));
 EXPECT_TRUE(all(1.));        // an obstacle is tracked: the waypoint speeds
 EXPECT_TRUE(c.planner()->current_idx());
 c.tracked({});ASSERT_TRUE(tick(.05));ASSERT_TRUE(tick(.3));
 EXPECT_TRUE(all(1.));        // held fast_revert_hold (0.3 s) after the last tracked obstacle
 ASSERT_TRUE(tick(.35));
 EXPECT_TRUE(all(7.4));       // clear again: the rule profile
 c.tracked({{4,4.3,-.15,.15,0,0}});ASSERT_TRUE(tick(.375));
 EXPECT_TRUE(all(1.));
}
TEST(Control, FastProfileOffOrWithoutRevertKeepsItsSpeeds) {
 MPPIParams p;p.samples=64;p.horizon=10;
 for(int prof:{0,1})for(int revert:{0,1}) {
  if(prof && revert)continue;
  b::NodeConfig n;n.fast_prof=prof;n.fast_revert=revert;
  b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  c.pose(10,0,1.57079632679,0);c.odometry(1);ASSERT_TRUE(c.control(0));
  c.tracked({{2,2.3,-.15,.15,0,0}});c.pose(10,0,1.57079632679,.025);ASSERT_TRUE(c.control(.025));
  const double want=prof?7.4:1.;   // off: the waypoint speeds; the rule profile without revert stays with an obstacle
  for(double v:c.geometry()->data().vx)EXPECT_NEAR(v,want,1e-9);
 }
}
TEST(Control, FastProfileKeepsItsModeOnSpeedUpdates) {
 MPPIParams p;p.samples=64;p.horizon=10;
 b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;
 b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 const auto gen=c.generation();
 f.v=Array(60,2);ASSERT_TRUE(f.load(c));EXPECT_EQ(c.generation(),gen+1);
 for(double v:c.geometry()->data().vx)EXPECT_NEAR(v,7.4,1e-9);   // rule mode: the new waypoint speeds wait for a revert
 c.pose(10,0,1.57079632679,0);c.odometry(1);c.tracked({{2,2.3,-.15,.15,0,0}});ASSERT_TRUE(c.control(0));
 for(double v:c.geometry()->data().vx)EXPECT_NEAR(v,2.,1e-9);    // reverted: the updated waypoint speeds
 f.v=Array(60,3);ASSERT_TRUE(f.load(c));EXPECT_EQ(c.generation(),gen+2);
 for(double v:c.geometry()->data().vx)EXPECT_NEAR(v,3.,1e-9);    // reverted: a speed update applies at once, as before
}
TEST(Control, FastProfileValidation) {
 auto make=[](b::NodeConfig n){b::ControlCore c(MPPIParams{},n);(void)c;};
 b::NodeConfig n;n.fast_prof=2;EXPECT_THROW(make(n),std::invalid_argument);
 n=b::NodeConfig{};n.fast_revert=-1;EXPECT_THROW(make(n),std::invalid_argument);
 n=b::NodeConfig{};n.fast_prof=1;n.fast_a_lat=0;EXPECT_THROW(make(n),std::invalid_argument);
 n=b::NodeConfig{};n.fast_prof=1;n.fast_a_dec=NAN;EXPECT_THROW(make(n),std::invalid_argument);
 n=b::NodeConfig{};n.fast_prof=1;n.fast_v_top=-1;EXPECT_THROW(make(n),std::invalid_argument);
 n=b::NodeConfig{};n.fast_prof=1;n.fast_revert_hold=-.1;EXPECT_THROW(make(n),std::invalid_argument);
 n=b::NodeConfig{};n.fast_a_lat=0;EXPECT_NO_THROW(make(n));   // unused while fast_prof is off
}
TEST(Control, FastProfileSightCapsBlindPoints) {
 // left (inner) wall 0.5 m on half the circle: the sight there is short. A fast_sight_min between the shortest and the
 // longest sight caps exactly those points at the waypoint speed; the rest keeps the rule profile (7.4 away from them).
 MPPIParams p;p.samples=64;p.horizon=10;
 Fixture f;for(int i=0;i<30;++i)f.l[i]=.5;
 b::ControlCore probe(p);ASSERT_TRUE(f.load(probe));
 const Array sight=sight_distance(probe.geometry()->data());
 double lo=sight[0],hi=sight[0];for(double s:sight){lo=std::min(lo,s);hi=std::max(hi,s);}
 ASSERT_LT(lo+1,hi);
 b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;n.fast_sight_min=(lo+hi)/2;
 b::ControlCore c(p,n);ASSERT_TRUE(f.load(c));
 const auto& vx=c.geometry()->data().vx;
 ASSERT_EQ(vx.size(),sight.size());
 auto check=[&](double wp){int capped=0,fast=0;
  for(std::size_t i=0;i<vx.size();++i){if(sight[i]<n.fast_sight_min){EXPECT_NEAR(vx[i],wp,1e-9)<<i;++capped;}else fast+=vx[i]>7.4-1e-9;}
  EXPECT_GT(capped,0);EXPECT_GT(fast,0);};
 check(1.);
 const Array rule=vx;
 c.pose(10,0,1.57079632679,0);c.odometry(1);c.tracked({{2,2.3,-.15,.15,0,0}});ASSERT_TRUE(c.control(0));
 for(double v:vx)EXPECT_NEAR(v,1.,1e-9);   // an obstacle is tracked: the waypoint speeds everywhere
 c.tracked({});c.pose(10,0,1.57079632679,.4);ASSERT_TRUE(c.control(.4));
 EXPECT_EQ(vx,rule);                       // clear again (after the 0.3 s hold): the same capped rule profile
 f.v=Array(60,2);ASSERT_TRUE(f.load(c));
 check(2.);                                // rule mode: a speed update moves the caps at once
 b::NodeConfig off=n;off.fast_sight_min=0;b::ControlCore c0(p,off);ASSERT_TRUE(f.load(c0));
 for(double v:c0.geometry()->data().vx)EXPECT_NEAR(v,7.4,1e-9);   // 0: no caps (the plain rule profile)
}
TEST(Control, FastSightMinValidation) {
 auto make=[](b::NodeConfig n){b::ControlCore c(MPPIParams{},n);(void)c;};
 b::NodeConfig n;n.fast_prof=1;n.fast_sight_min=-1;EXPECT_THROW(make(n),std::invalid_argument);
 n.fast_sight_min=NAN;EXPECT_THROW(make(n),std::invalid_argument);
 n.fast_sight_min=INFINITY;EXPECT_THROW(make(n),std::invalid_argument);
 n.fast_sight_min=4.25;EXPECT_NO_THROW(make(n));
 n=b::NodeConfig{};n.fast_sight_min=-1;EXPECT_NO_THROW(make(n));   // unused while fast_prof is off
}
TEST(Control, ClearanceEachPricesEveryNarrowObstacle) {
 // K146 (a test seed, 8th lap): the plan-wide smallest clearance hid the narrow right gap of the third obstacle,
 // and the same-side run (tight_thr) made the narrow right the cheaper choice.
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.5),Array(4,1.5));
 const Obstacle a{4.0,4.3,.10,1.40,0.,0.},b{6.3,6.6,-1.03,-.23,0.,0.};   // a: right only; b: narrow right (0.47 m), wide left
 auto run=[&](int each,std::vector<Obstacle> obs) {
  b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.merge_cap=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;
  o.tight_thr=.05;o.tight_body=1;o.cl_each=each;
  b::GroupPlanner g(tr.data(),o);return g.plan(1.,-1.1,3.,obs);
 };
 auto off=run(0,{a,b});ASSERT_TRUE(off);ASSERT_EQ(off->sides.size(),2u);
 EXPECT_EQ(off->sides[0],-1);EXPECT_EQ(off->sides[1],-1);   // off: the smallest clearance (0.08) is above tight_thr, so both-right is free
 auto on=run(1,{a,b});ASSERT_TRUE(on);ASSERT_EQ(on->sides.size(),2u);
 EXPECT_EQ(on->sides[0],-1);EXPECT_EQ(on->sides[1],1);     // on: the narrow right of b pays 300*(0.2-0.08) on its own, so b is passed left
 EXPECT_GT(on->cost,off->cost);
 auto lone_off=run(0,{a}),lone_on=run(1,{a});ASSERT_TRUE(lone_off);ASSERT_TRUE(lone_on);
 EXPECT_EQ(lone_on->sides,lone_off->sides);EXPECT_DOUBLE_EQ(lone_on->cost,lone_off->cost);   // roomy gap and walls: no change
}
TEST(Control, ClearanceEachIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_cl_each=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int each:{0,1}) {
  b::NodeConfig n;n.grp_cl_each=each;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).cl_each,each);
 }
}
TEST(Control, FastRevertCutBringsTheCommandDownOnce) {
 // radius 10 m circle: the rule profile is 7.4 everywhere, the waypoints say 1 m/s. The car drives 5 m/s when an obstacle
 // (far ahead, off the line) is tracked, so the revert swaps the reference to 1 m/s. With the cut the command drops to the
 // waypoint speed at once; without it the command follows the MPPI plan, still above. Once the car is down the cut lets go.
 MPPIParams p;p.samples=64;p.horizon=10;
 auto make=[&](int cut){b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;n.fast_revert_cut=cut;return std::make_unique<b::ControlCore>(p,n);};
 auto off=make(0),on=make(1);Fixture f;ASSERT_TRUE(f.load(*off));ASSERT_TRUE(f.load(*on));
 auto tick=[&](b::ControlCore& c,double t,double v){c.pose(10,0,1.57079632679,t);c.odometry(v);auto d=c.control(t);EXPECT_TRUE(d && !d->stop);return d?d->speed:NAN;};
 const std::vector<Obstacle> far{{20,20.3,1.0,1.3,0,0}};
 EXPECT_DOUBLE_EQ(tick(*off,0,5),tick(*on,0,5));                 // rule mode, nothing tracked: the same command
 off->tracked(far);on->tracked(far);
 const double plain=tick(*off,.025,5),cut=tick(*on,.025,5);
 EXPECT_GT(plain,1.+1e-6);EXPECT_LE(cut,1.+1e-9);                 // reverted at 5 m/s: only the cut is at the waypoint speed
 EXPECT_DOUBLE_EQ(tick(*off,.05,.9),tick(*on,.05,.9));            // the car is below the waypoint speed: the cut lets go
 EXPECT_DOUBLE_EQ(tick(*off,.075,5),tick(*on,.075,5));            // the same revert, fast again: it does not come back
 off->tracked({});on->tracked({});
 tick(*off,.1,5);tick(*on,.1,5);
 EXPECT_DOUBLE_EQ(tick(*off,.45,5),tick(*on,.45,5));              // clear and past the hold: rule mode again
 off->tracked(far);on->tracked(far);
 EXPECT_GT(tick(*off,.475,5),1.+1e-6);EXPECT_LE(tick(*on,.475,5),1.+1e-9);   // a new revert arms it again
}
TEST(Control, FastRevertCutIsValidated) {
 MPPIParams p;p.samples=8;p.horizon=5;
 auto make=[&](b::NodeConfig n){b::ControlCore c(p,n);};
 b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;
 for(int bad:{-1,2}){n.fast_revert_cut=bad;EXPECT_THROW(make(n),std::invalid_argument);}
 n.fast_revert_cut=1;EXPECT_NO_THROW(make(n));
 n=b::NodeConfig{};n.fast_revert_cut=1;EXPECT_NO_THROW(make(n));   // unused while fast_prof is off
}
TEST(Control, SettleIsValidatedAndTheRuleHolds) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_settle=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 {b::NodeConfig n;n.grp_settle=1;EXPECT_NO_THROW((b::ControlCore(p,n)));}
 // settled: within half the gap clearance of the gap target, and still within it at the gap when driving straight on
 EXPECT_TRUE(b::settled_for(-.20,0.,1.0,-.23,.125));     // 3 cm off, straight
 EXPECT_FALSE(b::settled_for(-.10,0.,1.0,-.23,.125));    // 13 cm off
 EXPECT_FALSE(b::settled_for(-.20,.2,1.0,-.23,.125));    // on the spot but heading 0.2 rad across: 20 cm off at the gap
 EXPECT_TRUE(b::settled_for(-.20,.2,.1,-.23,.125));      // the same heading right at the gap: 2 cm more
 EXPECT_TRUE(b::settled_for(-.20,.2,-.5,-.23,.125));     // beside the gap already: only the position counts
}
TEST(Control, SettleTheGroupPlannerReportsTheNextTightGap) {
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,2.4),Array(4,.56));
 b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.merge_cap=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.cl_each=1;
 {b::GroupPlanner g(tr.data(),o);EXPECT_FALSE(g.tight_next());   // no plan yet
  auto r=g.plan(.2,-.1,6.,{Obstacle{2.6,2.9,.13,1.60,0.,0.}});ASSERT_TRUE(r);ASSERT_EQ(r->sides[0],-1);   // the tight right (c 0.19)
  auto t=g.tight_next();ASSERT_TRUE(t);
  EXPECT_NEAR((*t)[0],2.4,1e-9);EXPECT_NEAR((*t)[1],.13-.155-.19,1e-9);EXPECT_NEAR((*t)[2],.19,1e-9);}
 {b::GroupPlanner g(tr.data(),o);
  auto r=g.plan(.2,0.,3.,{Obstacle{2.6,2.9,-.15,.15,0.,0.}});ASSERT_TRUE(r);ASSERT_EQ(r->sides[0],1);     // the roomy left of an obstacle on the line
  EXPECT_FALSE(g.tight_next());}
}
TEST(Control, LockRoomierLeavesATightHeldSideForAReachableRoomySide) {
 // 5 obstacles, a test seed, lap 3: the obstacle after the U-turn comes into view 3 m ahead, right at the lock distance. The first
 // look picked the tight left by a hair; from the next cycle the roomy right was far cheaper and reachable, but locked out.
 const Obstacle a{8.0,8.3,-.1,.1,0.,0.};
 auto run=[&](int on,double left_wall,double cd,double v) {
  TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,left_wall),Array(4,1.5));
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.lock_roomier=on;
  b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,8.15,0.,1,0.);
  return g.plan(5.6,cd,v,{a});   // 2.4 m before the obstacle: inside the lock distance
 };
 // left wall 0.7: the left gap keeps 0.145 (tight), the right keeps c_pref
 auto off=run(0,.7,0.,2.),on=run(1,.7,0.,2.);ASSERT_TRUE(off);ASSERT_TRUE(on);
 EXPECT_EQ(off->sides[0],1);                    // off: the lock keeps the tight left
 EXPECT_EQ(on->sides[0],-1);                    // on: moves to the roomy right (0.505 m away, needs 1.3 m at 2 m/s)
 EXPECT_LT(on->cost,off->cost);
 auto fast=run(1,.7,0.,4.);ASSERT_TRUE(fast);   // at 4 m/s the same move needs 2.6 m: out of reach, the lock holds
 EXPECT_EQ(fast->sides[0],1);
 // left wall 1.5: both sides keep c_pref. The right is cheaper from d -0.3, but it is not roomier: the lock holds as before.
 auto same0=run(0,1.5,-.3,2.),same1=run(1,1.5,-.3,2.);ASSERT_TRUE(same0);ASSERT_TRUE(same1);
 EXPECT_EQ(same0->sides[0],1);EXPECT_EQ(same1->sides[0],1);EXPECT_EQ(same0->cost,same1->cost);
}
TEST(Control, LockRoomierIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_lock_roomier=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int on:{0,1}) {
  b::NodeConfig n;n.grp_lock_roomier=on;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).lock_roomier,on);
 }
}
TEST(Control, SwitchReachIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_switch_reach=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int on:{0,1}) {
  b::NodeConfig n;n.grp_switch_reach=on;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).switch_reach,on);
 }
}
TEST(Control, FastRevertSelRevertsOnlyForObstaclesNearTheLine) {
 // radius 10 m circle (rule profile 7.4, waypoints 1 m/s), car on the line. A box whose near edge is 1.2 m off the line is
 // 1.045 m away after the half width (0.155), more than obs_margin_d (0.4): with fast_revert_sel the rule profile stays.
 // 0.5 m off is 0.345 m, inside: it reverts. A box behind the car does not count. Without fast_revert_sel all of them revert.
 MPPIParams p;p.samples=64;p.horizon=10;p.obs_margin_d=.4;
 auto all=[](const b::ControlCore& c,double want){for(double v:c.geometry()->data().vx)if(std::abs(v-want)>1e-9)return false;return true;};
 for(int sel:{0,1}) {
  b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;n.fast_revert_sel=sel;
  b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  const double L=c.geometry()->data().length;
  double t=0;auto tick=[&](){c.pose(10,0,1.57079632679,t);c.odometry(1);auto d=c.control(t);t+=.5;return d && !d->stop;};
  ASSERT_TRUE(tick());EXPECT_TRUE(all(c,7.4));
  c.tracked({{2,2.3,1.2,1.5,0,0}});ASSERT_TRUE(tick());
  EXPECT_TRUE(all(c,sel?7.4:1.)) << sel;     // far off the line on the left
  c.tracked({{2,2.3,-1.5,-1.2,0,0}});ASSERT_TRUE(tick());
  EXPECT_TRUE(all(c,sel?7.4:1.)) << sel;     // the same on the right
  c.tracked({{2,2.3,.5,.8,0,0}});ASSERT_TRUE(tick());
  EXPECT_TRUE(all(c,1.)) << sel;             // near the line: reverts
  c.tracked({});ASSERT_TRUE(tick());EXPECT_TRUE(all(c,7.4));
  c.tracked({{L-3,L-2.7,-.15,.15,0,0}});ASSERT_TRUE(tick());
  EXPECT_TRUE(all(c,sel?7.4:1.)) << sel;     // on the line but already behind the car
  c.tracked({{2,2.3,-.15,.15,0,0}});ASSERT_TRUE(tick());
  EXPECT_TRUE(all(c,1.)) << sel;             // on the line ahead
 }
}
TEST(Control, FastRevertSelValidation) {
 auto make=[](b::NodeConfig n){b::ControlCore c(MPPIParams{},n);(void)c;};
 b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;
 for(int bad:{-1,2}){n.fast_revert_sel=bad;EXPECT_THROW(make(n),std::invalid_argument);}
 n.fast_revert_sel=1;EXPECT_NO_THROW(make(n));
}
TEST(Control, FastRevertWinCapsOnlyAroundTheObstacle) {
 // radius 10 m circle (rule profile 7.4, waypoints 1 m/s), car on the line at s 0. With fast_revert_win 2 an obstacle on
 // the line at s 5-5.3 caps the reference at 1 m/s from s 3 to past the box, with a braking ramp before it, and the far
 // side of the loop keeps 7.4. With fast_revert_sel a box far off the line, or one behind the car, adds no cap.
 MPPIParams p;p.samples=64;p.horizon=10;p.obs_margin_d=.4;
 for(int sel:{0,1}) {
  b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;n.fast_revert_sel=sel;n.fast_revert_win=2.;
  b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  const double L=c.geometry()->data().length;
  auto at=[&](double s){const auto& d=c.geometry()->data();return d.vx[static_cast<std::size_t>(std::lround(s/d.spacing))%d.vx.size()];};
  double t=0;auto tick=[&](){c.pose(10,0,1.57079632679,t);c.odometry(1);auto d=c.control(t);t+=.5;return d && !d->stop;};
  ASSERT_TRUE(tick());EXPECT_NEAR(at(4),7.4,1e-9);
  c.tracked({{5,5.3,1.2,1.5,0,0}});ASSERT_TRUE(tick());
  EXPECT_NEAR(at(5.1),sel?7.4:1.,1e-9) << sel;               // far off the line (before any group plan around a box)
  c.tracked({});ASSERT_TRUE(tick());EXPECT_NEAR(at(5.1),7.4,1e-9);   // gone after the hold
  c.tracked({{L-3,L-2.7,-.15,.15,0,0}});ASSERT_TRUE(tick());
  EXPECT_NEAR(at(L-2.9),7.4,1e-9) << sel;                     // on the line but behind the car
  c.tracked({{5,5.3,-.15,.15,0,0}});ASSERT_TRUE(tick());
  EXPECT_NEAR(at(3.3),1.,1e-9);EXPECT_NEAR(at(5.1),1.,1e-9);EXPECT_NEAR(at(5.4),1.,1e-9);   // the window
  EXPECT_GT(at(2),1.5);EXPECT_LT(at(2),7.4);                  // braking into it
  EXPECT_NEAR(at(L/2),7.4,1e-9);EXPECT_NEAR(at(L-8),7.4,1e-9);   // the rest of the loop
  c.tracked({});ASSERT_TRUE(tick());EXPECT_NEAR(at(5.1),7.4,1e-9);
 }
}
TEST(Control, FastRevertWinValidation) {
 auto make=[](b::NodeConfig n){b::ControlCore c(MPPIParams{},n);(void)c;};
 b::NodeConfig n;n.fast_prof=1;n.fast_revert=1;
 for(double bad:{-1.,double(NAN),double(INFINITY)}){n.fast_revert_win=bad;EXPECT_THROW(make(n),std::invalid_argument);}
 n.fast_revert_win=2.;EXPECT_NO_THROW(make(n));
}
TEST(Control, KeepReleaseKeepsTheWayBackAfterTheLastObstacle) {
 // A box on the line at s 8.0-8.3 of a straight. The plan made at s 5 passes it and comes back to the line release (3 m)
 // after its end. At s 8.4 the car centre is past the box: without keep_release there is no plan any more; with it the rest
 // of the same plan stays, measured from the car, until its end. Past the end it is gone for good.
 TrackGeometry tr({0,40,40,0},{0,0,40,40},Array(4,3.),Array(4,1.5),Array(4,1.5));
 const Obstacle a{8.0,8.3,-.15,.15,0.,0.};
 for(int on:{0,1}) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.keep_release=on;
  b::GroupPlanner g(tr.data(),o);
  auto first=g.plan(5.,0.,4.,{a});ASSERT_TRUE(first);
  const double end=5.+first->knots_s.back();
  EXPECT_NEAR(first->knots_d.back(),0.,1e-12);
  auto beside=g.plan(8.4,.5,4.,{a});
  if(!on){EXPECT_FALSE(beside);continue;}
  ASSERT_TRUE(beside);
  EXPECT_NEAR(beside->knots_s.front(),0.,1e-12);
  EXPECT_NEAR(beside->knots_s.back(),end-8.4,1e-9);
  EXPECT_NEAR(beside->knots_d.back(),0.,1e-12);
  EXPECT_GT(std::abs(beside->knots_d.front()),.1);   // still out beside the box
  EXPECT_TRUE(beside->sides.empty());
  EXPECT_FALSE(g.plan(end+.1,0.,4.,{a}));
  EXPECT_FALSE(g.plan(8.6,0.,4.,{a}));
 }
}
TEST(Control, KeepReleaseIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_keep_release=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int on:{0,1}) {
  b::NodeConfig n;n.grp_keep_release=on;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).keep_release,on);
 }
}
TEST(Control, ExitReachSeesTheWallClosingInPastTheBox) {
 // A straight with a box on the line at s 8.0-8.3 and 1.3 m on both sides of it. Past the box the left wall closes in to 0.7 m
 // (s 9.5-10.5). At 6 m/s the car can come back only 0.05 m in 1.7 m, so the left pass is tight: with exit_reach its target
 // clearance drops below c_pref and the plan takes the roomy right; without it both sides look the same.
 Array x,y,l,r;
 for(int i=0;i<=80;++i){x.push_back(.5*i);y.push_back(0);const double s=.5*i;l.push_back(s>=9.5 && s<=10.5?.7:1.3);r.push_back(1.3);}
 for(auto [px,py]:{std::pair<double,double>{40,20},{40,40},{20,40},{0,40},{0,20}}){x.push_back(px);y.push_back(py);l.push_back(1.3);r.push_back(1.3);}
 TrackGeometry tr(x,y,Array(x.size(),6.),l,r);
 const Obstacle a{8.0,8.3,-.15,.15,0.,0.};
 auto run=[&](int on,int force) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.cl_each=1;o.exit_reach=on;o.rear=.105;
  if(force){o.force_side=force;}
  b::GroupPlanner g(tr.data(),o);return g.plan(4.,0.,6.,{a});
 };
 auto off=run(0,1),on=run(1,1);ASSERT_TRUE(off);ASSERT_TRUE(on);   // both forced to the left
 ASSERT_EQ(off->sides[0],1);ASSERT_EQ(on->sides[0],1);
 double off_d=0,on_d=0;for(double d:off->knots_d)off_d=std::max(off_d,d);for(double d:on->knots_d)on_d=std::max(on_d,d);
 EXPECT_NEAR(off_d,.15+.155+.25,1e-6);                        // c_pref beside the box
 EXPECT_LT(on_d,off_d-.05);                                   // tight: the wall past the box counts
 auto free=run(1,0);ASSERT_TRUE(free);EXPECT_EQ(free->sides[0],-1);   // takes the roomy right
}
TEST(Control, ExitReachIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;p.obs_margin_s=.35;
 for(int bad:{-1,4}){b::NodeConfig n;n.grp_exit_reach=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int on:{0,1,2,3}) {
  b::NodeConfig n;n.grp_exit_reach=on;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).exit_reach,on);
  EXPECT_DOUBLE_EQ(b::GroupPlannerTestAccess::options(*c.group()).exit_ms,.35);
 }
}
TEST(Control, ExitReachTwoCountsTheWayBackAtTheProfileSpeed) {
 // The straight of ExitReachSeesTheWallClosingInPastTheBox, the left forced. exit_reach 1 counts the way back past the box at
 // the car's speed, exit_reach 2 at the fastest profile speed over the way back. A 2 m/s profile with the car at 6 m/s gives
 // more way back than 6 m/s: the left target is wider than with 1 and still narrower than without. A 6 m/s profile with the
 // car at 2 m/s is the other way round.
 auto make=[](double vx) {
  Array x,y,l,r;
  for(int i=0;i<=80;++i){x.push_back(.5*i);y.push_back(0);const double s=.5*i;l.push_back(s>=9.5 && s<=10.5?.7:1.3);r.push_back(1.3);}
  for(auto [px,py]:{std::pair<double,double>{40,20},{40,40},{20,40},{0,40},{0,20}}){x.push_back(px);y.push_back(py);l.push_back(1.3);r.push_back(1.3);}
  return TrackGeometry(x,y,Array(x.size(),vx),l,r);
 };
 const Obstacle a{8.0,8.3,-.15,.15,0.,0.};
 auto left=[&](const TrackGeometry& tr,int mode,double v) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.cl_each=1;o.exit_reach=mode;o.rear=.105;
  o.force_side=1;
  b::GroupPlanner g(tr.data(),o);auto p=g.plan(4.,0.,v,{a});EXPECT_TRUE(p);
  double m=0;if(p){EXPECT_EQ(p->sides[0],1);for(double d:p->knots_d)m=std::max(m,d);}return m;
 };
 const auto slow=make(2.);
 const double off=left(slow,0,6.),one=left(slow,1,6.),two=left(slow,2,6.);
 EXPECT_LT(one,two-.01);EXPECT_LT(two,off-.01);
 const auto fast=make(6.);
 EXPECT_LT(left(fast,2,2.),left(fast,1,2.)-.01);
}
TEST(Control, ExitReachThreeSteersOnlyTowardARoomySide) {
 // The straight of ExitReachSeesTheWallClosingInPastTheBox (left wall 1.3 m closing to 0.7 m past the box). With 1.3 m on the
 // right, the right gets the full clearance: exit_reach 3 counts the left walls past the box as 1 does and takes the right.
 // With the right at 0.75 m, the right is tight beside the box itself: 3 keeps the left as without exit_reach, 1 narrows it.
 auto make=[](double right) {
  Array x,y,l,r;
  for(int i=0;i<=80;++i){x.push_back(.5*i);y.push_back(0);const double s=.5*i;l.push_back(s>=9.5 && s<=10.5?.7:1.3);r.push_back(right);}
  for(auto [px,py]:{std::pair<double,double>{40,20},{40,40},{20,40},{0,40},{0,20}}){x.push_back(px);y.push_back(py);l.push_back(1.3);r.push_back(right);}
  return TrackGeometry(x,y,Array(x.size(),6.),l,r);
 };
 const Obstacle a{8.0,8.3,-.15,.15,0.,0.};
 auto plan=[&](const TrackGeometry& tr,int mode,int force) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.cl_each=1;o.exit_reach=mode;o.rear=.105;
  if(force){o.force_side=force;}
  b::GroupPlanner g(tr.data(),o);return g.plan(4.,0.,6.,{a});
 };
 auto top=[](const auto& p){double m=0;if(p)for(double d:p->knots_d)m=std::max(m,d);return m;};
 const auto wide=make(1.3);
 auto w1=plan(wide,1,1),w3=plan(wide,3,1);ASSERT_TRUE(w1);ASSERT_TRUE(w3);
 EXPECT_DOUBLE_EQ(top(w3),top(w1));                                  // the right is roomy: the same as 1
 auto wf=plan(wide,3,0);ASSERT_TRUE(wf);EXPECT_EQ(wf->sides[0],-1);
 const auto tight=make(.75);
 auto t0=plan(tight,0,1),t1=plan(tight,1,1),t3=plan(tight,3,1);ASSERT_TRUE(t0);ASSERT_TRUE(t1);ASSERT_TRUE(t3);
 EXPECT_DOUBLE_EQ(top(t3),top(t0));                                  // the right is tight beside the box: the same as 0
 EXPECT_LT(top(t1),top(t0)-.05);
}
TEST(Control, TightAllIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,2}){b::NodeConfig n;n.grp_tight_all=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int all:{0,1}) {
  b::NodeConfig n;n.grp_tight_all=all;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).tight_all,all);
 }
}
TEST(Control, TightAllDiscountsAWallOnlyWhenTheCarIsPastEveryObstacleOfTheRun) {
 // 5 obstacles, a test seed, lap 3: the first obstacle sits far left, so the car is "already right of it" anywhere.
 // That alone lowered the wall threshold to tight_thr for a both-right run that squeezes the second obstacle against
 // the right wall. With tight_all the car must already be right of every obstacle of the run, so the run pays the
 // full wall cost while the car is still in front of the second obstacle.
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,2.4),Array(4,.56));
 const Obstacle far_left{4.0,4.3,1.45,1.75,0.,0.},on_line{6.3,6.6,.05,.35,0.,0.};
 auto cost=[&](int all,double cd) {
  b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.merge_cap=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;
  o.tight_thr=.05;o.tight_body=1;o.cl_each=1;o.force_side=-1;o.tight_all=all;
  b::GroupPlanner g(tr.data(),o);auto r=g.plan(1.,cd,3.,{far_left,on_line});return r?r->cost:NAN;
 };
 const double plain=cost(0,0.),strict=cost(1,0.);
 ASSERT_TRUE(std::isfinite(plain));ASSERT_TRUE(std::isfinite(strict));
 EXPECT_GT(strict,plain+10.);                 // car on the line, in front of the second obstacle: no discount any more
 EXPECT_DOUBLE_EQ(cost(0,-.3),cost(1,-.3));   // car already right of both (body clear of 0.05): the discount stays
}
TEST(Control, SliverSideIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 {b::NodeConfig n;n.grp_sliver_w=-.1;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(double w:{0.,.25}) {
  b::NodeConfig n;n.grp_sliver_w=w;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_DOUBLE_EQ(b::GroupPlannerTestAccess::options(*c.group()).sliver_w,w);
 }
}
TEST(Control, SliverSideDropsASideTheGrownBoxWouldClose) {
 // A straight, 0.55 m to the left wall and 1.3 m to the right. A 1 cm sliver of a box sits just right of the line: the left
 // looks passable (0.26 m free), but a 0.25 m box grown to the left leaves 0.02 m. sliver_w drops the left while the right
 // stays open with the grown box and can be reached. A full-size box, or a car too close to reach the right, keeps the left.
 Array x,y,l,r;
 for(int i=0;i<=80;++i){x.push_back(.5*i);y.push_back(0);l.push_back(.55);r.push_back(1.3);}
 for(auto [px,py]:{std::pair<double,double>{40,20},{40,40},{20,40},{0,40},{0,20}}){x.push_back(px);y.push_back(py);l.push_back(.55);r.push_back(1.3);}
 TrackGeometry tr(x,y,Array(x.size(),6.),l,r);
 auto side=[&](double w,double cs,double cd,const Obstacle& a) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.cl_each=1;o.c_min=.05;o.sliver_w=w;
  o.force_side=1;   // the left forced: the right only when the left has no target
  b::GroupPlanner g(tr.data(),o);auto p=g.plan(cs,cd,4.,{a});return p && !p->sides.empty()?p->sides[0]:0;
 };
 const Obstacle sliver{8.0,8.02,-.03,-.02,0.,0.},full{8.0,8.25,-.25,0.,0.,0.};
 EXPECT_EQ(side(0.,3.,.1,sliver),1);      // as seen: the left is open
 EXPECT_EQ(side(.25,3.,.1,sliver),-1);    // grown to the left it closes the left: the right
 EXPECT_EQ(side(.25,3.,.1,full),1);       // a full-size box: as seen
 EXPECT_EQ(side(.25,7.6,.27,sliver),1);   // 0.4 m ahead: the right cannot be reached any more, the left stays
}
TEST(Control, WallLagIsValidated) {
 MPPIParams p;p.samples=64;p.horizon=10;p.wall_hit_w=1000;p.wall_corner=1;p.wall_lag_tau=-.1;
 {b::ControlCore c(p);Fixture f;bool ok=true;try{ok=f.load(c);}catch(const std::invalid_argument&){ok=false;}EXPECT_FALSE(ok);}
 p.wall_lag_tau=.1;p.wall_lag_hit=2;
 {b::ControlCore c(p);Fixture f;bool ok=true;try{ok=f.load(c);}catch(const std::invalid_argument&){ok=false;}EXPECT_FALSE(ok);}
 p.wall_lag_hit=1;b::ControlCore c(p);Fixture f;ASSERT_TRUE(f.load(c));
 c.pose(10,0,1.57079632679,0);c.odometry(-.1);auto good=c.control(0);ASSERT_TRUE(good);EXPECT_FALSE(good->stop);
}
TEST(Control, SliverGeoIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,3}){b::NodeConfig n;n.grp_sliver_geo=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 b::NodeConfig n;n.grp_sliver_geo=1;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
 EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).sliver_geo,1);
}
TEST(Control, SliverGeoDropsAClosedSideTheSteeringCanLeave) {
 // the SliverSide straight: a 1 cm sliver just right of the line, the left closed by the grown box. 2.5 m ahead the right
 // is out of reach at 4 m/s (shift_ay needs 3.75 m) but within the steering limit: sliver_geo drops the left.
 // 1 m ahead the right is beyond the steering limit too: the left stays.
 Array x,y,l,r;
 for(int i=0;i<=80;++i){x.push_back(.5*i);y.push_back(0);l.push_back(.55);r.push_back(1.3);}
 for(auto [px,py]:{std::pair<double,double>{40,20},{40,40},{20,40},{0,40},{0,20}}){x.push_back(px);y.push_back(py);l.push_back(.55);r.push_back(1.3);}
 TrackGeometry tr(x,y,Array(x.size(),6.),l,r);
 auto side=[&](int geo,double cs) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.cl_each=1;o.c_min=.05;o.sliver_w=.25;o.sliver_geo=geo;
  o.force_side=1;
  b::GroupPlanner g(tr.data(),o);auto p=g.plan(cs,.1,4.,{Obstacle{8.0,8.02,-.03,-.02,0.,0.}});return p && !p->sides.empty()?p->sides[0]:0;
 };
 EXPECT_EQ(side(0,5.5),1);    // off: the right out of reach at the present speed, the left kept
 EXPECT_EQ(side(1,5.5),-1);   // on: the right within the steering limit
 EXPECT_EQ(side(1,7.0),1);    // 1 m ahead: beyond the steering limit as well
 EXPECT_EQ(side(0,3.),-1);    // far enough for the present speed: the right either way
 EXPECT_EQ(side(1,3.),-1);
 // 2: at 4 m/s (the profile is 6 m/s) the ramp from 2.5 m ahead needs 8.7 m/s^2 > shift_ay: the left stays;
 // from 3 m ahead 5.8 m/s^2: the left is dropped (the present speed alone still needs 3.75 m)
 EXPECT_EQ(side(2,5.5),1);
 EXPECT_EQ(side(2,5.0),-1);
 EXPECT_EQ(side(0,5.0),1);
}
TEST(Control, KeepLineDoesNotLeaveTheLineForAFarObstacle) {
 // 1 obstacle, a test seed, lap 4: an obstacle 2.4 m left of the line. Passing it on the right needs no shift at all, but the
 // pass target was "c_pref beside the obstacle", 1.8 m off the line. keep_line keeps such a target on the line.
 // The scene here is the same case scaled to this small track: the obstacle starts 0.9 m off the line (target 0.495 m).
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,3.5),Array(4,3.5));
 auto run=[&](int keep,Obstacle ob) {
  b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.merge_cap=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.keep_line=keep;
  b::GroupPlanner g(tr.data(),o);return g.plan(1.,0.,3.,{ob});
 };
 auto off_line=[](const GroupPlan& g){double m=0;for(std::size_t i=0;i<std::size_t(g.knots_d.size());++i)m=std::max(m,std::abs(g.knots_d[i]));return m;};
 const Obstacle left{4.0,4.3,.90,1.20,0.,0.},right{4.0,4.3,-1.20,-.90,0.,0.},on_line{4.0,4.3,-.15,.15,0.,0.};
 auto off=run(0,left),on=run(1,left);ASSERT_TRUE(off);ASSERT_TRUE(on);
 EXPECT_EQ(off->sides[0],-1);EXPECT_EQ(on->sides[0],-1);
 EXPECT_GT(off_line(*off),.4);      // off: pulled to 0.90-0.155-c_pref=0.495, right beside the obstacle
 EXPECT_LT(off_line(*on),1e-9);     // on: stays on the line
 auto off_r=run(0,right),on_r=run(1,right);ASSERT_TRUE(off_r);ASSERT_TRUE(on_r);
 EXPECT_EQ(on_r->sides[0],1);EXPECT_GT(off_line(*off_r),.4);EXPECT_LT(off_line(*on_r),1e-9);
 auto plain=run(0,on_line),kept=run(1,on_line);ASSERT_TRUE(plain);ASSERT_TRUE(kept);   // an obstacle on the line: nothing changes
 EXPECT_EQ(plain->sides,kept->sides);EXPECT_EQ(plain->cost,kept->cost);
 ASSERT_EQ(plain->knots_d.size(),kept->knots_d.size());
 for(std::size_t i=0;i<std::size_t(plain->knots_d.size());++i)EXPECT_DOUBLE_EQ(plain->knots_d[i],kept->knots_d[i]);
 // A far obstacle followed by another one in the same group: its target also sets the car up for the next obstacle,
 // so the group is planned as before (5 obstacles, a test seed, lap 3: keeping the line there made a narrow wall-side run cheaper).
 auto pair=[&](int keep) {
  b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.merge_cap=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.keep_line=keep;
  b::GroupPlanner g(tr.data(),o);return g.plan(1.,0.,3.,{left,Obstacle{6.3,6.6,.05,.35,0.,0.}});
 };
 auto g0=pair(0),g1=pair(1);ASSERT_TRUE(g0);ASSERT_TRUE(g1);
 EXPECT_EQ(g0->sides,g1->sides);EXPECT_EQ(g0->cost,g1->cost);
 ASSERT_EQ(g0->knots_d.size(),g1->knots_d.size());
 for(std::size_t i=0;i<std::size_t(g0->knots_d.size());++i)EXPECT_DOUBLE_EQ(g0->knots_d[i],g1->knots_d[i]);
}
TEST(Control, KeepLineIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,3}){b::NodeConfig n;n.grp_keep_line=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int keep:{0,1,2}) {
  b::NodeConfig n;n.grp_keep_line=keep;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).keep_line,keep);
 }
}
TEST(Control, KeepLineTwoNeitherPullsTheCarOutNorBack) {
 // The far obstacle of KeepLineDoesNotLeaveTheLineForAFarObstacle (0.9 m left of the line, target 0.495 m without keep_line).
 // keep_line 2 aims no farther toward the obstacle than the line or the car, whichever is nearer to it: from the line it
 // stays on the line as 1; a car already out past the target keeps the target as 0; a car halfway out stays where it is.
 TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,3.5),Array(4,3.5));
 auto beside=[&](int keep,double cd) {
  b::Options o;o.half_width=.155;o.range=12.;o.merge=1;o.merge_cap=1;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.keep_line=keep;
  b::GroupPlanner g(tr.data(),o);auto p=g.plan(1.,cd,3.,{Obstacle{4.0,4.3,.90,1.20,0.,0.}});
  EXPECT_TRUE(p);if(!p)return double(NAN);EXPECT_EQ(p->sides[0],-1);
  const auto& s=p->knots_s;const auto& d=p->knots_d;const double x=3.15;   // beside the obstacle (3.0-3.3 m ahead)
  for(std::size_t i=1;i<std::size_t(s.size());++i)if(s[i]>=x){const double f=(x-s[i-1])/std::max(s[i]-s[i-1],1e-9);return d[i-1]+f*(d[i]-d[i-1]);}
  return d.back();
 };
 EXPECT_NEAR(beside(2,0.),beside(1,0.),1e-9);
 EXPECT_NEAR(beside(2,0.),0.,1e-9);
 EXPECT_NEAR(beside(0,.6),.495,1e-6);
 EXPECT_NEAR(beside(2,.6),beside(0,.6),1e-9);
 EXPECT_LT(beside(1,.6),.05);
 EXPECT_NEAR(beside(2,.3),.3,1e-6);
}
TEST(Control, SliverMppiGrowsTheBoxAwayFromThePlannedSide) {
 // A plan passing A (a 0.1 m sliver) on the right and B (0.3 m wide) on the left; C (a sliver) is not in the plan.
 const std::vector<Obstacle> obs{{5.,5.1,0.,.1,0.,0.},{8.,8.3,-.3,0.,0.,0.},{12.,12.05,.2,.25,0.,0.}};
 GroupPlan g;g.sides={-1,1};g.obs_idx={0,1};g.cost=0;g.n=2;g.car_s=0;
 auto r=grow_slivers(obs,g,.25);
 ASSERT_EQ(r.size(),obs.size());
 EXPECT_DOUBLE_EQ(r[0].d_lo,0.);EXPECT_DOUBLE_EQ(r[0].d_hi,.25);    // passed on the right: grown to the left, 0.25 wide
 EXPECT_DOUBLE_EQ(r[0].s_start,5.);EXPECT_DOUBLE_EQ(r[0].s_end,5.1);
 EXPECT_DOUBLE_EQ(r[1].d_lo,-.3);EXPECT_DOUBLE_EQ(r[1].d_hi,0.);    // not a sliver
 EXPECT_DOUBLE_EQ(r[2].d_lo,.2);EXPECT_DOUBLE_EQ(r[2].d_hi,.25);    // not in the plan
 g.sides={1,1};r=grow_slivers(obs,g,.25);
 EXPECT_DOUBLE_EQ(r[0].d_lo,.1-.25);EXPECT_DOUBLE_EQ(r[0].d_hi,.1); // passed on the left: grown to the right
 r=grow_slivers(obs,g,0.);
 EXPECT_DOUBLE_EQ(r[0].d_lo,0.);EXPECT_DOUBLE_EQ(r[0].d_hi,.1);     // off
 g.obs_idx.clear();r=grow_slivers(obs,g,.25);
 EXPECT_DOUBLE_EQ(r[0].d_lo,0.);EXPECT_DOUBLE_EQ(r[0].d_hi,.1);     // a plan without obstacle indices: nothing to grow
}
TEST(Control, SliverMppiPlanNamesItsObstacles) {
 // The planner sorts its rows by distance; obs_idx names each side's obstacle in the list it was handed.
 TrackGeometry tr({0,20,20,0},{0,0,20,20},Array(4,3.),Array(4,.9),Array(4,.9));
 b::Options o;o.half_width=.155;o.range=12.;
 b::GroupPlanner g(tr.data(),o);
 auto p=g.plan(1.,0.,3.,{Obstacle{8.0,8.3,-.35,-.05,0.,0.},Obstacle{4.0,4.3,.05,.35,0.,0.},Obstacle{30.,30.3,0.,.3,0.,0.}});
 ASSERT_TRUE(p);
 ASSERT_EQ(p->sides.size(),std::size_t(2));
 EXPECT_EQ(p->obs_idx,(std::vector<int>{1,0}));
}
TEST(Control, SliverMppiFeedsTheGrownBoxToTheMppi) {
 // The test circle; a 0.1 m sliver on the line 3.5 m ahead: the plan passes it on one side and the MPPI now sees the box
 // grown to the other side, so its command changes. A box wider than the width is left as it is: the same command.
 Fixture f;f.v=Array(60,6.);
 auto run=[&](double w,const std::vector<Obstacle>& obs) {
  MPPIParams p;p.samples=256;p.horizon=30;p.lam=50.;p.grp_plan=1;p.shield_speed=1.5;p.w_speed=2.;p.grp_sliver_mppi=w;
  b::NodeConfig n;n.diagnostics=true;
  b::ControlCore c(p,n);EXPECT_TRUE(f.load(c));
  const double a=.3;c.pose(10*std::cos(a),10*std::sin(a),a+1.57079632679,0);c.odometry(5.);
  c.tracked(obs);
  auto out=c.control(0);EXPECT_TRUE(out);
  return std::make_pair(out?out->steer:NAN,out?out->speed:NAN);
 };
 const std::vector<Obstacle> sliver{{6.5,6.6,-.05,.05,0.,0.}},wide{{6.5,6.8,-.3,.3,0.,0.}};
 auto s0=run(0.,sliver),s1=run(.25,sliver),w0=run(0.,wide),w1=run(.25,wide);
 EXPECT_TRUE(s1.first!=s0.first || s1.second!=s0.second);
 EXPECT_DOUBLE_EQ(w1.first,w0.first);EXPECT_DOUBLE_EQ(w1.second,w0.second);
}
TEST(Control, NoZigzagDropsAHeldZigzag) {
 // the scene of LockBreakDropsAHeldZigzag: inside the lock the held left side of the first box makes a 0.9 m jump
 // in 1 m to the right of the second box. no_zigzag drops it for passing both on the right, without any cost margin
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle first{3.0,3.3,-.25,-.05,0.,0.},block{4.3,4.4,-.2,.85,0.,0.};
 auto run=[&](int no_zigzag,double v) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.no_zigzag=no_zigzag;
  b::GroupPlanner g(tr.data(),o);
  auto a=g.plan(0.,.1,v,{first,block});EXPECT_TRUE(a);   // the second box is still out of range
  if(a){EXPECT_EQ(a->sides.size(),1u);EXPECT_EQ(a->sides[0],1);}   // the car is left of the box: picks and locks the left
  return g.plan(1.4,.1,v,{first,block});
 };
 auto held=run(0,2.);ASSERT_TRUE(held);ASSERT_EQ(held->sides.size(),2u);
 EXPECT_EQ(held->sides[0],1);EXPECT_EQ(held->sides[1],-1);     // off: the held zigzag
 auto freed=run(1,2.);ASSERT_TRUE(freed);ASSERT_EQ(freed->sides.size(),2u);
 EXPECT_EQ(freed->sides[0],-1);EXPECT_EQ(freed->sides[1],-1);  // on: both on the right
}
TEST(Control, NoZigzagKeepsAZigzagWhoseReplacementIsOutOfReach) {
 // the same scene at 8 m/s: the right side of the first box (1.6 m ahead) cannot be reached any more, so nothing changes
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle first{3.0,3.3,-.25,-.05,0.,0.},block{4.3,4.4,-.2,.85,0.,0.};
 auto run=[&](int no_zigzag) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.no_zigzag=no_zigzag;
  b::GroupPlanner g(tr.data(),o);
  g.plan(0.,.1,8.,{first,block});
  return g.plan(1.4,.1,8.,{first,block});
 };
 auto off=run(0),on=run(1);ASSERT_TRUE(off);ASSERT_TRUE(on);
 EXPECT_EQ(on->sides,off->sides);EXPECT_DOUBLE_EQ(on->cost,off->cost);
}
TEST(Control, NoZigzagKeepsAPlanWithoutAZigzag) {
 // one box locked on the left; the car drifts right, so the right side becomes the cheaper one: no zigzag, the lock holds
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle box{3.0,3.3,-.25,-.05,0.,0.};
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.no_zigzag=1;
 b::GroupPlanner g(tr.data(),o);
 auto a=g.plan(0.,.1,2.,{box});ASSERT_TRUE(a);ASSERT_EQ(a->sides.size(),1u);EXPECT_EQ(a->sides[0],1);
 auto c=g.plan(1.4,-.3,2.,{box});ASSERT_TRUE(c);ASSERT_EQ(c->sides.size(),1u);EXPECT_EQ(c->sides[0],1);
}
TEST(Control, NoZigzagTwoMeasuresTheShiftOverTheRamp) {
 // the first box is locked on the left (target about 0.36); a box 1.5 m behind it leaves only its right side (target about -0.05).
 // the 0.4 m shift over the 1.5 m gap is no zigzag for 1, but the search ramp is 0.9 m (0.3 m off each box): a zigzag for 2
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle first{3.0,3.3,-.25,-.05,0.,0.},block{4.8,5.1,.36,.85,0.,0.};
 auto run=[&](int no_zigzag) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.no_zigzag=no_zigzag;
  b::GroupPlanner g(tr.data(),o);
  auto a=g.plan(0.,.1,1.5,{first,block});EXPECT_TRUE(a);
  if(a){EXPECT_EQ(a->sides.size(),1u);EXPECT_EQ(a->sides[0],1);}
  return g.plan(1.4,.1,1.5,{first,block});
 };
 auto off=run(0),one=run(1),two=run(2);ASSERT_TRUE(off);ASSERT_TRUE(one);ASSERT_TRUE(two);
 ASSERT_EQ(off->sides.size(),2u);EXPECT_EQ(off->sides[0],1);EXPECT_EQ(off->sides[1],-1);
 EXPECT_EQ(one->sides,off->sides);
 ASSERT_EQ(two->sides.size(),2u);EXPECT_EQ(two->sides[0],-1);EXPECT_EQ(two->sides[1],-1);
}
TEST(Control, NoZigzagIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 {b::NodeConfig n;n.grp_no_zigzag=5;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int z:{0,1,2,3,4}) {
  b::NodeConfig n;n.grp_no_zigzag=z;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).no_zigzag,z);
 }
}
TEST(Control, ReachGeoKeepsTheLockForASideBeyondTheSteeringLimit) {
 // the scene of LockRoomierLeavesATightHeldSideForAReachableRoomySide. 1.4 m before the box at 1 m/s, from d 0.2, the roomy
 // right (0.705 m away) passes the shift-acceleration test (0.76 m) but its ramp (1.1 m) needs a curvature of 2.9: beyond the
 // steering limit. reach_geo keeps the held tight left there; 2.4 m before the box (ramp 2.1 m) it still moves right.
 const Obstacle a{8.0,8.3,-.1,.1,0.,0.};
 auto run=[&](int geo,double s,double cd,double v) {
  TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,.7),Array(4,1.5));
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=12.;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;
  o.lock_roomier=1;o.reach_geo=geo;
  b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,8.15,0.,1,0.);
  return g.plan(s,cd,v,{a});
 };
 auto off=run(0,6.6,.2,1.),on=run(1,6.6,.2,1.);ASSERT_TRUE(off);ASSERT_TRUE(on);
 EXPECT_EQ(off->sides[0],-1);   // off: lock_roomier moves to the right
 EXPECT_EQ(on->sides[0],1);     // on: out of steering reach, the lock holds
 auto far0=run(0,5.6,0.,2.),far1=run(1,5.6,0.,2.);ASSERT_TRUE(far0);ASSERT_TRUE(far1);
 EXPECT_EQ(far0->sides[0],-1);EXPECT_EQ(far1->sides[0],-1);EXPECT_DOUBLE_EQ(far0->cost,far1->cost);
}
TEST(Control, ReachGeoTwoSkipsAFirstChoiceBeyondTheSteeringLimit) {
 // a new box 1.8 m ahead, the car at d 0.15. The left gap is tight (clearance 0.095), the right roomy but 0.755 m away:
 // its 1.5 m ramp needs a curvature of 1.66, beyond the steering limit; the left one 0.45. Off and 1 pick the cheaper right,
 // 2 the left. 1.0 m ahead both ramps are beyond it: 2 then searches as before.
 const Obstacle box{4.0,4.3,-.2,.1,0.,0.};
 auto run=[&](int geo,double s) {
  TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.6),Array(4,1.5));
  b::Options o;o.half_width=.155;o.range=4.;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.reach_geo=geo;
  b::GroupPlanner g(tr.data(),o);
  return g.plan(s,.15,1.,{box});
 };
 auto off=run(0,2.2),one=run(1,2.2),two=run(2,2.2);ASSERT_TRUE(off);ASSERT_TRUE(one);ASSERT_TRUE(two);
 EXPECT_EQ(off->sides[0],-1);EXPECT_EQ(one->sides,off->sides);EXPECT_DOUBLE_EQ(one->cost,off->cost);
 EXPECT_EQ(two->sides[0],1);
 auto off_near=run(0,3.0),two_near=run(2,3.0);ASSERT_TRUE(off_near);ASSERT_TRUE(two_near);
 EXPECT_EQ(two_near->sides,off_near->sides);EXPECT_DOUBLE_EQ(two_near->cost,off_near->cost);
 // 5: the first choice is free again (as off), the steering limit only guards the replacement of a held side
 auto five=run(5,2.2);ASSERT_TRUE(five);EXPECT_EQ(five->sides,off->sides);EXPECT_DOUBLE_EQ(five->cost,off->cost);
}
TEST(Control, ExitHoldKeepsTheHeldSideBesideTheBox) {
 // a straight, 1.3 m both sides beside the box, the right closing to 0.4 m past it. exit_reach 3 narrows the right
 // (the left past the box is roomy): no right target. The right held, the left out of reach at 6 m/s: exit_hold keeps
 // the right; at 1.5 m/s the left is in reach and it flips as without.
 Array x,y,l,r;
 for(int i=0;i<=80;++i){x.push_back(.5*i);y.push_back(0);const double s=.5*i;l.push_back(1.3);r.push_back(s>=8.5 && s<=10.5?.4:1.3);}
 for(auto [px,py]:{std::pair<double,double>{40,20},{40,40},{20,40},{0,40},{0,20}}){x.push_back(px);y.push_back(py);l.push_back(1.3);r.push_back(1.3);}
 TrackGeometry tr(x,y,Array(x.size(),6.),l,r);
 const Obstacle a{8.0,8.3,-.15,.15,0.,0.};
 auto run=[&](int hold,double v) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.cl_each=1;o.exit_reach=3;o.rear=.105;o.exit_hold=hold;
  o.commit=3;o.commit_fit=1;
  b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,8.15,0.,-1,0.);
  return g.plan(4.,0.,v,{a});
 };
 auto off=run(0,6.),on=run(1,6.),slow=run(1,1.5);ASSERT_TRUE(off);ASSERT_TRUE(on);ASSERT_TRUE(slow);
 if(off->sides[0]!=1 || on->sides[0]!=-1 || slow->sides[0]!=1)std::fprintf(stderr,"EXITHOLD off %d on %d slow %d\n",off->sides[0],on->sides[0],slow->sides[0]);
 EXPECT_EQ(off->sides[0],1);EXPECT_EQ(on->sides[0],-1);EXPECT_EQ(slow->sides[0],1);
 {MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
  for(int bad:{-1,3}){b::NodeConfig n;n.grp_exit_hold=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
  b::NodeConfig n;n.grp_exit_hold=1;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).exit_hold,1);}
}
TEST(Control, ExitHoldTwoKeepsAHeldSideNearTheThreshold) {
 // as ExitHoldKeepsTheHeldSideBesideTheBox with the left wall at 0.98 m: the left past the box keeps 0.52 m, just over
 // 2*c_pref (0.5). Slow (the left in reach), exit_hold 1 drops the held right and flips; 2 keeps it (0.52 < 0.55).
 Array x,y,l,r;
 for(int i=0;i<=80;++i){x.push_back(.5*i);y.push_back(0);const double s=.5*i;l.push_back(.98);r.push_back(s>=8.5 && s<=10.5?.4:1.3);}
 for(auto [px,py]:{std::pair<double,double>{40,20},{40,40},{20,40},{0,40},{0,20}}){x.push_back(px);y.push_back(py);l.push_back(1.3);r.push_back(1.3);}
 TrackGeometry tr(x,y,Array(x.size(),6.),l,r);
 const Obstacle a{8.0,8.3,-.15,.15,0.,0.};
 auto run=[&](int hold,bool held) {
  b::Options o;o.half_width=.155;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.cl_each=1;o.exit_reach=3;o.rear=.105;o.exit_hold=hold;
  o.commit=3;o.commit_fit=1;
  b::GroupPlanner g(tr.data(),o);if(held)b::GroupPlannerTestAccess::remember(g,8.15,0.,-1,0.);
  return g.plan(4.,0.,1.5,{a});
 };
 auto one=run(1,true),two=run(2,true),first=run(2,false),first1=run(1,false);
 ASSERT_TRUE(one);ASSERT_TRUE(two);ASSERT_TRUE(first);ASSERT_TRUE(first1);
 if(one->sides[0]!=1 || two->sides[0]!=-1)std::fprintf(stderr,"EXITHOLD2 one %d two %d\n",one->sides[0],two->sides[0]);
 EXPECT_EQ(one->sides[0],1);EXPECT_EQ(two->sides[0],-1);
 EXPECT_EQ(first->sides,first1->sides);   // the first choice is as with 1
}
TEST(Control, BrakeMuIsValidated) {
 MPPIParams p;p.samples=8;p.horizon=5;
 for(double bad:{-1.}){b::NodeConfig n;n.brake_mu=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 {b::NodeConfig n;n.brake_mu=9.;n.brake_k=0.;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 {b::NodeConfig n;n.brake_mu=9.;EXPECT_NO_THROW((b::ControlCore(p,n)));}
 for(int bad:{-1,2}){b::NodeConfig n;n.arc_escape_guard_cmd=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 {b::NodeConfig n;n.arc_escape_guard_cmd=1;EXPECT_NO_THROW((b::ControlCore(p,n)));}
}
TEST(Control, BetweenSharesOneTargetForTwoBoxesSideBySide) {
 // two boxes side by side at s 4.0-4.3, the gap between them d -0.1..0.35. Passed between, without between the two own
 // targets differ (a jump of the line inside 0.3 m); with between both boxes get the middle of the two.
 const Obstacle lo{4.0,4.3,-.3,-.1,0.,0.},hi{4.0,4.3,.35,.55,0.,0.};
 auto run=[&](int between) {
  TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.6),Array(4,.6));
  b::Options o;o.half_width=.155;o.range=4.;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.merge=1;o.between=between;
  b::GroupPlanner g(tr.data(),o);
  return g.plan(2.0,.1,2.,{lo,hi});
 };
 auto off=run(0),on=run(1);ASSERT_TRUE(off);ASSERT_TRUE(on);
 ASSERT_EQ(on->sides.size(),2u);EXPECT_NE(on->sides[0],on->sides[1]);
 {
  double lo_d=1e9,hi_d=-1e9;for(std::size_t i=1;i+1<on->knots_d.size();++i){lo_d=std::min(lo_d,on->knots_d[i]);hi_d=std::max(hi_d,on->knots_d[i]);}
  EXPECT_NEAR(hi_d-lo_d,0.,1e-9);EXPECT_NEAR(lo_d,.125,1e-6);
 }
 {MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
  for(int bad:{-1,2}){b::NodeConfig n;n.grp_between=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
  b::NodeConfig n;n.grp_between=1;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).between,1);}
}
TEST(Control, ReachGeoIsValidatedAndReachesThePlanner) {
 MPPIParams p;p.samples=8;p.horizon=5;p.grp_plan=1;p.grp_clearance=1;
 for(int bad:{-1,6}){b::NodeConfig n;n.grp_reach_geo=bad;EXPECT_THROW((b::ControlCore(p,n)),std::invalid_argument);}
 for(int z:{0,1,2,3,4,5}) {
  b::NodeConfig n;n.grp_reach_geo=z;b::ControlCore c(p,n);Fixture f;ASSERT_TRUE(f.load(c));
  EXPECT_EQ(b::GroupPlannerTestAccess::options(*c.group()).reach_geo,z);
 }
}
TEST(Control, NoZigzagThreeDropsAHeldZigzag) {
 // the scene of NoZigzagDropsAHeldZigzag: from the left of the first box to the right of the second the body moves 0.46 m
 // in a 1.0 m gap, where two full-lock arcs make 0.39 m. Three drops it like one.
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle first{3.0,3.3,-.25,-.05,0.,0.},block{4.3,4.4,-.2,.85,0.,0.};
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.no_zigzag=3;
 b::GroupPlanner g(tr.data(),o);
 auto a=g.plan(0.,.1,2.,{first,block});ASSERT_TRUE(a);ASSERT_EQ(a->sides.size(),1u);EXPECT_EQ(a->sides[0],1);
 auto c=g.plan(1.4,.1,2.,{first,block});ASSERT_TRUE(c);ASSERT_EQ(c->sides.size(),2u);
 EXPECT_EQ(c->sides[0],-1);EXPECT_EQ(c->sides[1],-1);
}
TEST(Control, NoZigzagThreeKeepsACrossingTheCarCanSteer) {
 // right of a box (d 0 to 0.35) and left of a box (d -0.4 to 0) 1.6 m behind it: the cheapest pair, as the other sides are
 // tight. One measures the 0.81 m between the targets as a zigzag (1.56 > 1.35) and moves to both on the left; the body only
 // moves 0.31 m and the gap is longer than two full-lock arcs (1.48 m): three keeps the crossing.
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle first{3.0,3.3,0.,.35,0.,0.},second{4.9,5.2,-.4,0.,0.,0.};
 auto run=[&](int z) {
  b::Options o;o.half_width=.155;o.range=6.;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.no_zigzag=z;
  b::GroupPlanner g(tr.data(),o);
  return g.plan(0.,-.2,2.,{first,second});
 };
 auto off=run(0),one=run(1),three=run(3);ASSERT_TRUE(off);ASSERT_TRUE(one);ASSERT_TRUE(three);
 ASSERT_EQ(off->sides.size(),2u);EXPECT_EQ(off->sides[0],-1);EXPECT_EQ(off->sides[1],1);
 EXPECT_NE(one->sides,off->sides);
 EXPECT_EQ(three->sides,off->sides);EXPECT_DOUBLE_EQ(three->cost,off->cost);
}
TEST(Control, ReachGeoTwoKeepsAnInnerShiftIntoACurve) {
 // a stadium (straights 10 m, half circles of radius 1 m turning left). A box 1 m into the curve, the car 1.8 m before it on
 // the straight at d 0. The inner (left) gap is tight, the outer (right) one roomy but 0.55 m away: at the ramp end, in the
 // curve, the right ramp needs 0.65 + 1.21 > 1.35. The left ramp (0.225 m inward) starts on the straight and ends where the
 // offset alone needs 1.29: nothing beyond the steering limit. Off picks the cheaper right; 2 the left.
 Array x,y;
 for(int i=0;i<20;++i){x.push_back(.5*i);y.push_back(0.);}
 for(int k=0;k<18;++k){double a=-1.57079632679+k*3.14159265359/18;x.push_back(10+std::cos(a));y.push_back(1+std::sin(a));}
 for(int i=0;i<20;++i){x.push_back(10-.5*i);y.push_back(2.);}
 for(int k=0;k<18;++k){double a=1.57079632679+k*3.14159265359/18;x.push_back(std::cos(a));y.push_back(1+std::sin(a));}
 const std::size_t n=x.size();
 TrackGeometry tr(x,y,Array(n,3.),Array(n,.45),Array(n,.9));
 const Obstacle box{11.0,11.3,-.2,0.,0.,0.};
 auto run=[&](int geo) {
  b::Options o;o.half_width=.155;o.range=4.;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=.05;o.kappa_soft=1;o.reach_geo=geo;
  b::GroupPlanner g(tr.data(),o);
  return g.plan(9.2,0.,1.,{box});
 };
 auto off=run(0),two=run(2);ASSERT_TRUE(off);ASSERT_TRUE(two);
 EXPECT_EQ(off->sides[0],-1);
 EXPECT_EQ(two->sides[0],1);
}
TEST(Control, NoZigzagThreeGrowsASliverTowardTheSidePassed) {
 // 5 obstacles, a test seed, lap 2: a 1 cm sliver (d 0.70) and, 0.39 m behind it, a box (d 0.04 to 0.27). As seen, the body
 // fits between them (d 0.425 to 0.545): no zigzag. The sliver is a box not fully seen yet: grown to sliver_w (0.25) toward
 // the side passed, the body has to move 0.12 m in the gap, where two full-lock arcs make 0.05 m: a zigzag.
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle sliver{3.0,3.01,.70,.71,0.,0.},box{3.4,3.6,.04,.27,0.,0.};
 auto run=[&](int z,double sw) {
  b::Options o;o.half_width=.155;o.range=5.;o.no_zigzag=z;o.sliver_w=sw;
  b::GroupPlanner g(tr.data(),o);
  return g.plan(0.,.3,2.,{sliver,box});
 };
 auto off=run(0,.25),seen=run(3,0.),grown=run(3,.25);ASSERT_TRUE(off);ASSERT_TRUE(seen);ASSERT_TRUE(grown);
 ASSERT_EQ(off->sides.size(),2u);EXPECT_EQ(off->sides[0],-1);EXPECT_EQ(off->sides[1],1);
 EXPECT_EQ(seen->sides,off->sides);
 ASSERT_EQ(grown->sides.size(),2u);EXPECT_EQ(grown->sides[0],-1);EXPECT_EQ(grown->sides[1],-1);
}
TEST(Control, ReachGeoThreeReleasesAHeldRampBeyondTheSteeringLimit) {
 // a box 1.4 m ahead, its left side held. From d -0.3 the left target (0.505) needs a 1.1 m ramp of curvature 3.3, beyond the
 // steering limit; the right one (0.205 m away) 0.84. Off and 2 keep the held left; 3 moves to the right.
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle box{3.0,3.3,-.1,.1,0.,0.};
 auto run=[&](int geo) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.reach_geo=geo;
  b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,3.15,0.,1,0.);
  return g.plan(1.6,-.3,2.,{box});
 };
 auto off=run(0),two=run(2),three=run(3);ASSERT_TRUE(off);ASSERT_TRUE(two);ASSERT_TRUE(three);
 EXPECT_EQ(off->sides[0],1);EXPECT_EQ(two->sides[0],1);
 EXPECT_EQ(three->sides[0],-1);
}
TEST(Control, ReachGeoThreeKeepsTheHeldSideWhenNoSideIsWithinTheLimit) {
 // the same box 0.9 m ahead from d -0.3: the right ramp (0.6 m) needs 2.8 too. Nothing within the limit: the lock holds.
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle box{3.0,3.3,-.1,.1,0.,0.};
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.reach_geo=3;
 b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,3.15,0.,1,0.);
 auto a=g.plan(2.1,-.3,2.,{box});ASSERT_TRUE(a);EXPECT_EQ(a->sides[0],1);
}
TEST(Control, NoZigzagFourKeepsTheMinimumClearanceFromEachBox) {
 // 5 obstacles, a test seed, lap 2: right of a box (d 0.63 to 0.84) and left of a box (d 0.05 to 0.29) 0.28 m behind it.
 // Three takes only the half widths: the body fits between them, no zigzag. The search keeps c_min from each box; with it
 // the body has to move 0.07 m in a gap where two full-lock arcs make 0.03 m. Four (three plus c_min) drops the crossing;
 // with c_min 0 four is three.
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.4));
 const Obstacle first{3.0,3.2,.63,.84,0.,0.},second{3.48,3.72,.05,.29,0.,0.};
 auto run=[&](int z,double cm) {
  b::Options o;o.half_width=.155;o.range=5.;o.clearance=1;o.cl_thr=.2;o.cl_w=300;o.c_min=cm;o.no_zigzag=z;
  b::GroupPlanner g(tr.data(),o);
  return g.plan(1.8,.12,1.,{first,second});
 };
 auto off=run(0,.05),three=run(3,.05),four=run(4,.05),three0=run(3,0.),four0=run(4,0.);
 ASSERT_TRUE(off);ASSERT_TRUE(three);ASSERT_TRUE(four);ASSERT_TRUE(three0);ASSERT_TRUE(four0);
 ASSERT_EQ(off->sides.size(),2u);EXPECT_EQ(off->sides[0],-1);EXPECT_EQ(off->sides[1],1);
 EXPECT_EQ(three->sides,off->sides);
 EXPECT_EQ(four0->sides,three0->sides);
 ASSERT_EQ(four->sides.size(),2u);EXPECT_EQ(four->sides[0],-1);EXPECT_EQ(four->sides[1],-1);
}
TEST(Control, ExtentMemKeepsTheBoxSeenBeforeASliver) {
 // 5 obstacles, a test seed, lap 8: a box seen whole (d -0.07 to 0.17), then only its face, a 1 cm sliver at d 0.05.
 std::vector<ExtentEntry> mem;
 const Obstacle box{23.31,23.54,-.07,.17,0.,0.},face{23.44,23.45,.05,.06,0.,0.},far{30.,30.3,0.,.3,0.,0.};
 auto r=merge_extents(mem,{box},3,.45);
 ASSERT_EQ(r.size(),1u);EXPECT_DOUBLE_EQ(r[0].d_lo,-.07);EXPECT_DOUBLE_EQ(r[0].d_hi,.17);
 r=merge_extents(mem,{face,far},3,.45);
 ASSERT_EQ(r.size(),2u);
 EXPECT_DOUBLE_EQ(r[0].d_lo,-.07);EXPECT_DOUBLE_EQ(r[0].d_hi,.17);EXPECT_DOUBLE_EQ(r[0].s_start,23.31);EXPECT_DOUBLE_EQ(r[0].s_end,23.54);
 EXPECT_DOUBLE_EQ(r[1].d_lo,0.);EXPECT_DOUBLE_EQ(r[1].d_hi,.3);   // nothing seen near it: as it is
 r=merge_extents(mem,{face},3,.45);EXPECT_DOUBLE_EQ(r[0].d_hi,.17);   // the merged box is what is remembered
 for(int k=0;k<4;++k)merge_extents(mem,{},3,.45);   // not seen for more than 3 ticks: forgotten
 r=merge_extents(mem,{face},3,.45);EXPECT_DOUBLE_EQ(r[0].d_lo,.05);EXPECT_DOUBLE_EQ(r[0].d_hi,.06);
 mem.clear();merge_extents(mem,{box},3,.45);
 const Obstacle joined{23.2,23.5,-.6,.1,0.,0.};   // the box run together with a wall: 0.7 m wide, not merged
 r=merge_extents(mem,{joined},3,.45);EXPECT_DOUBLE_EQ(r[0].d_lo,-.6);EXPECT_DOUBLE_EQ(r[0].d_hi,.1);
}
TEST(Control, ExtentMemFeedsTheUnionToThePlannerAndTheMppi) {
 // The test circle: a 0.3 m box 3.5 m ahead, then only a 1 cm face of it. With the memory the second command is the one
 // for the box; without it, the one for the face. A box seen far away first changes nothing.
 Fixture f;f.v=Array(60,6.);
 auto run=[&](int mem,const std::vector<Obstacle>& first,const std::vector<Obstacle>& second) {
  MPPIParams p;p.samples=256;p.horizon=30;p.lam=50.;p.grp_plan=1;p.shield_speed=1.5;p.w_speed=2.;p.grp_extent_mem=mem;
  b::NodeConfig n;n.diagnostics=true;
  b::ControlCore c(p,n);EXPECT_TRUE(f.load(c));
  const double a=.3;c.pose(10*std::cos(a),10*std::sin(a),a+1.57079632679,0);c.odometry(5.);
  c.tracked(first);auto o1=c.control(0);EXPECT_TRUE(o1);
  c.tracked(second);auto o2=c.control(.05);EXPECT_TRUE(o2);
  return std::make_pair(o2?o2->steer:NAN,o2?o2->speed:NAN);
 };
 const std::vector<Obstacle> box{{6.5,6.8,-.15,.15,0.,0.}},face{{6.6,6.61,-.15,-.14,0.,0.}},away{{20.,20.3,-.15,.15,0.,0.}};
 auto off=run(0,box,face),on=run(40,box,face);
 EXPECT_TRUE(on.first!=off.first || on.second!=off.second);
 auto off2=run(0,away,face),on2=run(40,away,face);
 EXPECT_DOUBLE_EQ(on2.first,off2.first);EXPECT_DOUBLE_EQ(on2.second,off2.second);
}
TEST(Control, ExtentOnlyWidensSliversNotBoxesSeenWhole) {
 // a box seen at d -0.07 to 0.17, then again whole but shifted (d -0.03 to 0.23: perception jitter), then as a sliver.
 // With only=0.25 the box seen whole is used as seen; the sliver becomes the union of what was seen.
 std::vector<ExtentEntry> mem;
 const Obstacle box{23.31,23.54,-.07,.17,0.,0.},jitter{23.33,23.56,-.03,.23,0.,0.},face{23.44,23.45,.05,.06,0.,0.};
 merge_extents(mem,{box},3,.45,.25);
 auto r=merge_extents(mem,{jitter},3,.45,.25);
 EXPECT_DOUBLE_EQ(r[0].d_lo,-.03);EXPECT_DOUBLE_EQ(r[0].d_hi,.23);EXPECT_DOUBLE_EQ(r[0].s_start,23.33);
 r=merge_extents(mem,{face},3,.45,.25);
 EXPECT_DOUBLE_EQ(r[0].d_lo,-.07);EXPECT_DOUBLE_EQ(r[0].d_hi,.23);EXPECT_DOUBLE_EQ(r[0].s_start,23.31);EXPECT_DOUBLE_EQ(r[0].s_end,23.56);
 mem.clear();merge_extents(mem,{box},3,.45,0.);
 r=merge_extents(mem,{jitter},3,.45,0.);   // 0: every box, as fx94
 EXPECT_DOUBLE_EQ(r[0].d_lo,-.07);EXPECT_DOUBLE_EQ(r[0].d_hi,.23);
}
TEST(Control, ReachGeoFourDoesNotMoveIntoATighterGap) {
 // a box 1.4 m ahead with a narrow right gap (target clearance 0.12) and a roomy left one (0.245), the left held.
 // From d -0.55 the left ramp is beyond the steering limit, the right one is not: 3 moves to the right, 4 keeps the left.
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle box{3.0,3.3,-.35,.1,0.,0.};
 auto run=[&](int geo) {
  b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.reach_geo=geo;
  b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,3.15,0.,1,0.);
  return g.plan(1.6,-.55,2.,{box});
 };
 auto three=run(3),four=run(4);ASSERT_TRUE(three);ASSERT_TRUE(four);
 EXPECT_EQ(three->sides[0],-1);
 EXPECT_EQ(four->sides[0],1);
}
TEST(Control, ReachGeoFourStillReleasesTowardAsMuchRoom) {
 // the fx92 scene: both gaps keep the full clearance, so 4 moves to the right as 3 does
 TrackGeometry tr({0,10,10,0},{0,0,10,10},Array(4,3.),Array(4,.9),Array(4,.9));
 const Obstacle box{3.0,3.3,-.1,.1,0.,0.};
 b::Options o;o.half_width=.155;o.switching=1;o.switch_lock=3.;o.range=4.;o.reach_geo=4;
 b::GroupPlanner g(tr.data(),o);b::GroupPlannerTestAccess::remember(g,3.15,0.,1,0.);
 auto a=g.plan(1.6,-.3,2.,{box});ASSERT_TRUE(a);EXPECT_EQ(a->sides[0],-1);
}

#include "arc_escape.hpp"
namespace {
// A 20 m square loop: straight edges, 2 m wide (1 m each side).
const TrackGeometry& square_track() {
 static std::unique_ptr<TrackGeometry> tr;
 if(!tr) {
  Array x,y;
  for(int i=0;i<200;++i){x.push_back(.1*i);y.push_back(0);}
  for(int i=0;i<200;++i){x.push_back(20);y.push_back(.1*i);}
  for(int i=0;i<200;++i){x.push_back(20-.1*i);y.push_back(20);}
  for(int i=0;i<200;++i){x.push_back(0);y.push_back(20-.1*i);}
  tr=std::make_unique<TrackGeometry>(x,y,Array(800,1.),Array(800,1.),Array(800,1.));
 }
 return *tr;
}
}
TEST(ArcEscape, FindsTheWayRoundABoxAhead) {
 b::ArcEscapeOptions o;
 auto p=b::find_arc_escape(square_track(),5.,0.,0.,{{6.,6.3,-.15,.15,0,0}},o);   // 1 m ahead (0.7 m is too close to swing round from straight)
 ASSERT_TRUE(p);EXPECT_GE(p->clearance,o.margin);EXPECT_NEAR(p->goal_ds,1.6,1e-9);EXPECT_TRUE(p->k1!=0. || p->k2!=0.);
}
TEST(ArcEscape, NoWayPastAWallToWallBox) {
 b::ArcEscapeOptions o;
 EXPECT_FALSE(b::find_arc_escape(square_track(),5.,0.,0.,{{5.7,6.,-1.,1.,0,0}},o));
}
TEST(ArcEscape, NothingAheadIsClear) {
 b::ArcEscapeOptions o;
 auto p=b::find_arc_escape(square_track(),5.,0.,0.,{{2.,2.3,-.15,.15,0,0}},o);   // 2.7 m behind
 ASSERT_TRUE(p);EXPECT_DOUBLE_EQ(p->goal_ds,0.);
}
TEST(ArcEscape, ThinBoxGrowsAwayFromTheCar) {
 b::ArcEscapeOptions o;std::vector<Obstacle> sliver{{5.6,5.61,.10,.11,0,0}};
 // the car on the left (d 0.5): the sliver is taken as 0.25 long and 0.25 wide, down to d -0.14
 EXPECT_LT(b::arc_escape_clearance(square_track(),5.,.5,5.6,-.05,0.,sliver,o),0.);
 EXPECT_GT(b::arc_escape_clearance(square_track(),5.,.5,5.6,.45,0.,sliver,o),.1);
}
namespace {
struct StopPlanner:PlannerRuntime {
 void bind_group_planner(mppi_racer::GroupPlanner&,GroupEvaluator)override{}
 std::optional<int> current_idx()const override{return 0;}
 double speed_profile(int)const override{return 1;}
 void apply_speed_profile(PreparedSpeedProfile)override{}
 MPPIResult step(const State&,const std::vector<Obstacle>&,bool,std::optional<double>,Profile*)override{
  MPPIResult r{};r.steer=0;r.accel=-2;r.speed=0;r.min_ttc=INFINITY;r.traj={{0,0,0,0},{0,0,0,0}};return r;
 }
};
struct EscapeRun { std::vector<double> speed,steer;std::vector<int> diag; };
EscapeRun escape_run(double wait,std::vector<Obstacle> boxes,double until,double max_s=4.) {
 b::NodeConfig n;n.arc_escape_s=wait;n.arc_escape_v=1.;n.arc_escape_max=max_s;n.arc_escape_margin=.03;n.speed_lookahead_steps=1;n.diagnostics=true;
 MPPIParams p;p.samples=8;p.horizon=5;
 b::ControlCore c(p,n);Fixture f;EXPECT_TRUE(f.load(c));
 b::ControlCoreTestAccess::planner(c,std::make_unique<StopPlanner>());
 EscapeRun out;
 for(int i=0;.025*i<=until+1e-9;++i) {
  const double now=.025*i;c.pose(10,0,1.57079632679,now);c.odometry(0);c.tracked(boxes);
  auto cmd=c.control(now);EXPECT_TRUE(cmd);if(!cmd)return out;
  out.speed.push_back(cmd->speed);out.steer.push_back(cmd->steer);out.diag.push_back(c.diagnostics().forced_stop);
  c.published(float(cmd->steer),float(cmd->speed),now);
 }
 return out;
}
}
TEST(Control, ArcEscapeDrivesAStandingCarRoundTheBox) {
 const std::vector<Obstacle> box{{1.,1.3,-.15,.15,0,0}};
 auto off=escape_run(0.,box,1.);
 for(double v:off.speed)EXPECT_DOUBLE_EQ(v,0.);                                     // off: stands, as before
 auto on=escape_run(.5,box,1.);
 EXPECT_DOUBLE_EQ(on.speed[19],0.);EXPECT_EQ(on.diag[19],0);                       // waits 0.5 s
 EXPECT_DOUBLE_EQ(on.speed[20],1.);EXPECT_EQ(on.diag[20],4);EXPECT_TRUE(std::isfinite(on.steer[20]));   // then drives round
 EXPECT_DOUBLE_EQ(on.speed.back(),1.);
}
TEST(Control, ArcEscapeStandsWhenThereIsNoWay) {
 auto r=escape_run(.5,{{.7,1.,-2.5,2.5,0,0}},1.1);
 for(double v:r.speed)EXPECT_DOUBLE_EQ(v,0.);
 EXPECT_EQ(r.diag[20],5);EXPECT_EQ(r.diag[21],0);EXPECT_EQ(r.diag[40],5);         // looks again every 0.5 s
}
TEST(Control, ArcEscapeGivesBackAfterItsTime) {
 auto r=escape_run(.5,{{1.,1.3,-.15,.15,0,0}},1.6,.3);                             // the car never moves (odometry 0)
 EXPECT_EQ(r.diag[20],4);EXPECT_EQ(r.diag[32],4);EXPECT_EQ(r.diag[33],0);EXPECT_DOUBLE_EQ(r.speed[33],0.);
 EXPECT_EQ(r.diag[53],0);EXPECT_EQ(r.diag[54],4);                                 // 0.5 s after giving back it tries again
}
TEST(Control, ArcEscapeIsValidated) {
 auto make=[](double s,double v,double mx,double m){b::NodeConfig n;n.arc_escape_s=s;n.arc_escape_v=v;n.arc_escape_max=mx;n.arc_escape_margin=m;b::ControlCore c(MPPIParams{},n);};
 EXPECT_THROW(make(-.1,1.,4.,.03),std::invalid_argument);
 EXPECT_THROW(make(.5,0.,4.,.03),std::invalid_argument);
 EXPECT_THROW(make(.5,1.,0.,.03),std::invalid_argument);
 EXPECT_THROW(make(.5,1.,4.,-.01),std::invalid_argument);
 EXPECT_NO_THROW(make(0.,0.,0.,-1.));
 EXPECT_NO_THROW(make(.5,1.,4.,.03));
}

#include <chrono>
#include <cstdio>
TEST(ArcEscape, SlowWheelsRuleOutAThrowOver) {
 b::ArcEscapeOptions o;const std::vector<Obstacle> box{{6.,6.3,-1.,.15,0,0}};   // only the left is open
 auto fast=b::find_arc_escape(square_track(),5.,0.,0.,box,o);
 ASSERT_TRUE(fast);
 o.kappa0=-1.35;o.krate=.5;                                          // wheels hard right, slow to come over
 EXPECT_FALSE(b::find_arc_escape(square_track(),5.,0.,0.,box,o));
}
TEST(ArcEscape, CapKeepsTheTurnAlreadyDriven) {
 b::ArcEscapeOptions o;o.cap=.05;const std::vector<Obstacle> box{{6.,6.3,-.15,.15,0,0}};
 o.k1_pref=1.35;auto l=b::find_arc_escape(square_track(),5.,0.,0.,box,o);
 o.k1_pref=-1.35;auto r=b::find_arc_escape(square_track(),5.,0.,0.,box,o);
 ASSERT_TRUE(l);ASSERT_TRUE(r);EXPECT_GT(l->k1,0.);EXPECT_LT(r->k1,0.);
 EXPECT_GE(l->clearance,o.margin);EXPECT_GE(r->clearance,o.margin);
}
TEST(ArcEscape, GuardSeesTheDeadEndAhead) {
 b::ArcEscapeOptions o;const std::vector<Obstacle> box{{6.,6.3,-.15,.15,0,0}};
 EXPECT_TRUE(b::arc_escape_way_after(square_track(),5.,0.,0.,0.,0.,box,o));
 EXPECT_FALSE(b::arc_escape_way_after(square_track(),5.,0.,0.,0.,.5,box,o));    // 0.5 m on, straight at it: too close
 EXPECT_TRUE(b::arc_escape_way_after(square_track(),5.,0.,0.,0.,.5,{{2.,2.3,-.15,.15,0,0}},o));   // nothing ahead
}
TEST(ArcEscape, SearchIsQuick) {
 b::ArcEscapeOptions o;o.kappa0=.3;o.krate=9.;o.cap=.05;o.k1_pref=-.5;
 const std::vector<Obstacle> box{{6.,6.3,-.15,.15,0,0},{7.5,7.8,.2,.5,0,0}};
 const auto t0=std::chrono::steady_clock::now();int found=0;
 for(int i=0;i<20;++i){found+=bool(b::find_arc_escape(square_track(),5.,.01*i,0.,box,o));}
 const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-t0).count()/20;
 std::printf("[arc_escape] full search %.2f ms\n",ms);EXPECT_GT(found,0);EXPECT_LT(ms,20.);
}
namespace {
struct DrivePlanner:PlannerRuntime {
 void bind_group_planner(mppi_racer::GroupPlanner&,GroupEvaluator)override{}
 std::optional<int> current_idx()const override{return 0;}
 double speed_profile(int)const override{return 1;}
 void apply_speed_profile(PreparedSpeedProfile)override{}
 MPPIResult step(const State&,const std::vector<Obstacle>&,bool,std::optional<double>,Profile*)override{
  MPPIResult r{};r.steer=0;r.accel=0;r.speed=.6;r.min_ttc=INFINITY;r.traj={{0,0,0,0},{0,0,0,0}};return r;
 }
};
EscapeRun guard_run(double guard,std::vector<Obstacle> boxes) {
 b::NodeConfig n;n.arc_escape_s=.5;n.arc_escape_v=1.;n.arc_escape_max=4.;n.arc_escape_margin=.03;
 n.arc_escape_sv=3.2;n.arc_escape_cap=.05;n.arc_escape_guard=guard;n.arc_escape_guard_v=1.;n.speed_lookahead_steps=1;n.diagnostics=true;
 MPPIParams p;p.samples=8;p.horizon=5;
 b::ControlCore c(p,n);Fixture f;EXPECT_TRUE(f.load(c));
 b::ControlCoreTestAccess::planner(c,std::make_unique<DrivePlanner>());
 EscapeRun out;
 for(int i=0;i<4;++i) {
  const double now=.025*i;c.pose(10,0,1.57079632679,now);c.odometry(.6);c.tracked(boxes);
  auto cmd=c.control(now);EXPECT_TRUE(cmd);if(!cmd)return out;
  out.speed.push_back(cmd->speed);out.steer.push_back(cmd->steer);out.diag.push_back(c.diagnostics().forced_stop);
  c.published(float(cmd->steer),float(cmd->speed),now);
 }
 return out;
}
}
TEST(Control, ArcEscapeGuardTakesOverBeforeTheDeadEnd) {
 const std::vector<Obstacle> box{{1.,1.3,-.15,.15,0,0}};
 auto off=guard_run(0.,box);
 for(int dg:off.diag)EXPECT_EQ(dg,0);                                // off: the MPPI drives on at it
 auto on=guard_run(.8,box);                                          // 0.48 m on there is no way left; from here there is
 EXPECT_EQ(on.diag[0],6);EXPECT_DOUBLE_EQ(on.speed[0],1.);EXPECT_NE(on.steer[0],0.);
 auto far=guard_run(.8,{{2.5,2.8,-.15,.15,0,0}});                    // a box far enough ahead: no need
 for(int dg:far.diag)EXPECT_EQ(dg,0);
}
TEST(Control, ArcEscapeGuardIsValidated) {
 auto make=[](double sv,double cap,double g,double gv){b::NodeConfig n;n.arc_escape_s=.5;n.arc_escape_sv=sv;n.arc_escape_cap=cap;n.arc_escape_guard=g;n.arc_escape_guard_v=gv;b::ControlCore c(MPPIParams{},n);};
 EXPECT_THROW(make(-1.,0.,0.,1.),std::invalid_argument);
 EXPECT_THROW(make(0.,-.1,0.,1.),std::invalid_argument);
 EXPECT_THROW(make(0.,0.,-.1,1.),std::invalid_argument);
 EXPECT_THROW(make(0.,0.,.5,0.),std::invalid_argument);
 EXPECT_NO_THROW(make(0.,0.,0.,0.));
 EXPECT_NO_THROW(make(3.2,.05,.5,1.));
}

TEST(ArcEscape, MemoryKeepsTheBoxSeenBefore) {
 b::ArcEscapeMemory mem;
 auto a=b::arc_escape_remember(square_track(),mem,{{6.,6.3,-.15,.15,0,0}},0.,1.5);
 ASSERT_EQ(a.size(),1u);
 auto c=b::arc_escape_remember(square_track(),mem,{{6.2,6.21,.1,.11,0,0},{9.,9.3,-.1,.1,0,0}},.5,1.5);   // a sliver of it, and another box
 ASSERT_EQ(c.size(),2u);
 EXPECT_DOUBLE_EQ(c[0].s_start,6.);EXPECT_DOUBLE_EQ(c[0].s_end,6.3);EXPECT_DOUBLE_EQ(c[0].d_lo,-.15);EXPECT_DOUBLE_EQ(c[0].d_hi,.15);
 auto d=b::arc_escape_remember(square_track(),mem,{{6.05,6.4,-.2,.1,0,0}},1.,1.5);   // seen again a bit larger: the union
 EXPECT_DOUBLE_EQ(d[0].s_end,6.4);EXPECT_DOUBLE_EQ(d[0].d_lo,-.2);EXPECT_DOUBLE_EQ(d[0].d_hi,.15);
 auto e=b::arc_escape_remember(square_track(),mem,{},2.1,1.5);                       // the far box was last seen at 0.5
 ASSERT_EQ(e.size(),1u);EXPECT_DOUBLE_EQ(e[0].s_end,6.4);
 EXPECT_TRUE(b::arc_escape_remember(square_track(),mem,{},2.6,1.5).empty());
}
namespace {
EscapeRun lost_run(int lost) {
 b::NodeConfig n;n.arc_escape_s=.5;n.arc_escape_v=1.;n.arc_escape_max=4.;n.arc_escape_margin=.03;n.arc_escape_lost=lost;
 n.speed_lookahead_steps=1;n.diagnostics=true;
 MPPIParams p;p.samples=8;p.horizon=5;
 b::ControlCore c(p,n);Fixture f;EXPECT_TRUE(f.load(c));
 b::ControlCoreTestAccess::planner(c,std::make_unique<DrivePlanner>());
 EscapeRun out;
 for(int i=0;i<=30;++i) {
  const double now=.025*i;c.pose(10,0,1.57079632679,now);c.odometry(0);
  if(i<24)c.tracked({{1.,1.3,-.15,.15,0,0}});else c.tracked({{.7,1.,-2.5,2.5,0,0}});   // the way closes on the way
  auto cmd=c.control(now);EXPECT_TRUE(cmd);if(!cmd)return out;
  out.speed.push_back(cmd->speed);out.steer.push_back(cmd->steer);out.diag.push_back(c.diagnostics().forced_stop);
  c.published(float(cmd->steer),float(cmd->speed),now);
 }
 return out;
}
}
TEST(Control, ArcEscapeLostGivesBackToTheMpc) {
 auto stand=lost_run(0);
 EXPECT_EQ(stand.diag[20],4);EXPECT_EQ(stand.diag[24],5);EXPECT_DOUBLE_EQ(stand.speed[24],0.);EXPECT_EQ(stand.diag[30],5);
 auto give=lost_run(1);
 EXPECT_EQ(give.diag[20],4);EXPECT_EQ(give.diag[24],7);for(int i=25;i<=30;++i)EXPECT_EQ(give.diag[i],0);   // the MPPI drives (here it stands: the way is shut)
}
TEST(Control, ArcEscapeMemIsValidated) {
 auto make=[](double m,int l){b::NodeConfig n;n.arc_escape_s=.5;n.arc_escape_mem=m;n.arc_escape_lost=l;b::ControlCore c(MPPIParams{},n);};
 EXPECT_THROW(make(-.1,0),std::invalid_argument);
 EXPECT_THROW(make(0.,2),std::invalid_argument);
 EXPECT_NO_THROW(make(1.5,1));
 auto ok=[](double m){b::NodeConfig n;n.obs_keep=m;b::ControlCore c(MPPIParams{},n);};
 EXPECT_THROW(ok(-.1),std::invalid_argument);EXPECT_NO_THROW(ok(1.5));
}

TEST(ArcEscape, GoalStopsBehindTheFirstGroupOfBoxes) {
 b::ArcEscapeOptions o;
 const std::vector<Obstacle> apart{{6.,6.3,-.15,.15,0,0},{6.9,7.2,-.9,-.6,0,0}},close{{6.,6.3,-.15,.15,0,0},{6.6,6.9,-.9,-.6,0,0}};
 auto all=b::find_arc_escape(square_track(),5.,0.,0.,apart,o);
 if(all)EXPECT_NEAR(all->goal_ds,2.5,1e-9);                           // as before: behind the farthest box (if a way reaches it)
 o.goal_link=.5;
 auto first=b::find_arc_escape(square_track(),5.,0.,0.,apart,o);
 ASSERT_TRUE(first);EXPECT_NEAR(first->goal_ds,1.6,1e-9);              // behind the first box only
 auto group=b::find_arc_escape(square_track(),5.,0.,0.,close,o);
 ASSERT_TRUE(group);EXPECT_NEAR(group->goal_ds,2.2,1e-9);              // a box 0.3 m on belongs to the group
}
TEST(Control, ArcEscapeLinkIsValidated) {
 auto make=[](double l){b::NodeConfig n;n.arc_escape_s=.5;n.arc_escape_link=l;b::ControlCore c(MPPIParams{},n);};
 EXPECT_THROW(make(-.1),std::invalid_argument);
 EXPECT_NO_THROW(make(.5));
}
