#include "mppi.hpp"
#include "numeric.hpp"
#include "vector_io.hpp"
#include <cmath>
#include <gtest/gtest.h>
#include <iomanip>
#include <iostream>

namespace {
using namespace mppi_racer;
using costs::Field;
using costs::Shape;
using vectors::Json;

const Json& fixture() {
    static const auto data=vectors::load(INTERNAL_FIXTURE);
    return data;
}
const TrackGeometry& track() {
    const auto& f=fixture();
    static const TrackGeometry tr(f.at("x"),f.at("y"),f.at("vx"),Array(400,1.5),Array(400,1.5));
    return tr;
}
MPPIParams params(const Json& j) {
    MPPIParams p;
#include "load_phase1_params.inc"
    return p;
}
MPPIParams options() { return params(fixture().at("options")); }
State state(const Json& a) { return {a[0],a[1],a[2],a[3]}; }
std::vector<Obstacle> obstacles(const Json& a) {
    std::vector<Obstacle> result;
    for (const auto& o:a) result.push_back({o[0],o[1],o[2],o[3],o[4],o[5]});
    return result;
}
ModelBatch batch(const Json& a) {
    const auto k=a.size(), t=a[0].size(), c=a[0][0].size();
    vectors::require_shape(a,{k,t,c});
    ModelBatch out({k,t,c});
    for (std::size_t i=0;i<k;++i) for (std::size_t j=0;j<t;++j) for (std::size_t l=0;l<c;++l)
        out.at({i,j,l})=vectors::number(a[i][j][l]);
    return out;
}
Field matrix(const Json& a) {
    Shape shape{a.size(),a.at(0).size()};
    vectors::require_shape(a,shape);
    Field f(shape);
    std::size_t i=0;
    for (const auto& row:a) for (const auto& value:row) f.values[i++]=vectors::number(value);
    return f;
}
void same(double a,double b) { EXPECT_TRUE(matches_reference(a,b)) << std::setprecision(17)<<a<<" vs "<<b; }
void check_array(const Array& a,const Json& b) {
    ASSERT_EQ(a.size(),b.size());
    for (std::size_t i=0;i<a.size();++i) same(a[i],vectors::number(b[i]));
}
void check_batch(const ModelBatch& a,const Json& b) {
    auto ref=batch(b);
    ASSERT_EQ(a.shape(),ref.shape());
    const auto [k,t,c]=a.shape();
    for (std::size_t i=0;i<k*t*c;++i) same(a.data()[i],ref.data()[i]);
}
using Errors=std::map<std::string,double>;
void check_field(const Field& actual,const Json& expected,const std::string& name,Errors& errors) {
    auto ref=matrix(expected);
    ASSERT_EQ(actual.shape,ref.shape) << name;
    auto& error=errors[name];
    for (std::size_t i=0;i<ref.values.size();++i) {
        double a=actual.values[i], b=ref.values[i];
        ASSERT_TRUE(matches_reference(a,b)) << name << "["<<i<<"] "<<std::setprecision(17)<<a<<" vs "<<b;
        if (std::isfinite(b)) error=std::max(error,std::abs(a-b));
    }
}
ModelRollout scenario_rollout(const MPPI& m) {
    return m.rollout(state(fixture().at("state")),.25,batch(fixture().at("controls")));
}
void check_stage(const std::string& name,Errors& errors) {
    SCOPED_TRACE(name);
    const auto& f=fixture();
    const auto& ref=f.at("stages").at(name);
    auto p=options();
    if (name=="memory") p.side_keep=1;
    MPPI m(track(),p,123,[]{return 0.;});
    auto obs=obstacles(f.at("obs"));
    m.idx=f.at("idx").get<int>();
    if (name=="empty") obs.clear();
    if (name=="single") obs.resize(1);
    if (name=="memory") { m.update_side_memory(obs); obs.clear(); }
    if (name=="group") {
        m.group=GroupGuide{-.25,[&](const Field& relative) {
            check_field(relative,f.at("group_s"),"group_relative_s",errors);
            return matrix(f.at("group_d"));
        }};
    }
    auto roll=scenario_rollout(m);
    StageTrace trace;
    auto out=m.stage_costs(roll.traj,roll.steer,*m.idx,obs,&trace);
    ASSERT_EQ(trace.terms.size(),ref.at("terms").size());
    for (const auto& term:ref.at("terms").items())
        check_field(trace.terms.at(term.key()),term.value(),term.key(),errors);
    std::vector<bool> mask;
    if (!ref.at("mask").is_null())
        for (const auto& row:ref.at("mask")) for (const auto& bit:row) mask.push_back(bit.get<bool>());
    ASSERT_EQ(trace.side_active,mask);
    check_field(out.cost,ref.at("cost"),"stage_costs",errors);
    check_field(out.ttc,ref.at("ttc"),"ttc",errors);
}
void handover(const char* name,Errors& errors) {
    const auto f=vectors::load(std::filesystem::path(VECTOR_DIR)/(std::string(name)+".json"));
    const auto& input=f.at("input");
    const auto& extra=fixture().at("handover").at(name);
    const auto& spec=f.at("track_input");
    auto n=spec.at("theta_count").get<std::size_t>();
    TrackGeometry tr(extra.at("x"),extra.at("y"),Array(n,spec.at("speed")),
                     Array(n,spec.at("boundary")),Array(n,spec.at("boundary")));
    MPPI m(tr,params(f.at("params")),1);
    auto st=state(input.at("state"));
    auto obs=obstacles(input.at("obstacles"));
    auto roll=m.rollout(st,input.at("steer_now"),batch(f.at("candidates")));
    const int idx=tr.locate(st.x,st.y);
    auto projection=m.frenet(roll.traj,idx);
    const auto [k,t]=projection.idx.shape();
    vectors::require_shape(f.at("projection_indices"),{k,t});
    for (std::size_t i=0;i<k;++i) for (std::size_t j=0;j<t;++j)
        ASSERT_EQ(projection.idx.at({i,j}),f.at("projection_indices")[i][j].get<int>());
    if (!obs.empty()) m.group=GroupGuide{tr.project(st.x,st.y,idx).s,[&](const Field&){return matrix(extra.at("dref"));}};
    StageTrace trace;
    auto result=m.stage_costs(roll.traj,roll.steer,idx,obs,&trace);
    for (const auto& [key,value]:trace.terms) check_field(value,f.at("cost_components").at(key),key,errors);
    check_field(result.cost,f.at("stage_costs"),"stage_costs",errors);
    check_field(result.ttc,f.at("ttc"),"ttc",errors);
}
TEST(MPPIInternal, InitialStateAndExplorationDefault) {
    MPPI m(track());
    same(m.params.exploration_fraction,0.);
    EXPECT_EQ(m.u.shape(),(DenseArray<double,2>::Shape{30,2}));
    for (std::size_t i=0;i<60;++i) same(m.u.data()[i],0.);
    same(m.prev_u.steer,0.); same(m.prev_u.accel,0.);
    ASSERT_EQ(m.times.size(),30u);
    for (std::size_t i=0;i<30;++i) same(m.times[i],(i+1)*.05);
    EXPECT_FALSE(m.idx || m.group || m.obs_mode);
    EXPECT_TRUE(m.side_memory.empty());
    auto p=options(); p.exploration_fraction=NAN;
    EXPECT_THROW(MPPI(track(),p),std::invalid_argument);
}
TEST(MPPIInternal, Wrap) {
    const double pi=std::acos(-1.);
    same(wrap_angle(pi),-pi); same(wrap_angle(-pi),-pi); same(wrap_angle(2*pi),0.);
    same(wrap_angle(std::nextafter(-pi,-INFINITY)),pi);
}
TEST(MPPIInternal, ReplayBypassesRngAndScaling) {
    auto p=options();
    MPPI m(track(),p,42),baseline(track(),p,42);
    m.noise_source=[](const NoiseRequest& r){
        EXPECT_EQ(r.samples,2u); same(r.steer_scale,.3); same(*r.sigma_accel,4.);
        Noise noise({r.samples,r.horizon,2}); noise.at({0,0,0})=9.; return noise;
    };
    same(m.sample_noise(.3,2.,4.).at({0,0,0}),9.);
    m.noise_source={};
    auto n=m.sample_noise(),b=baseline.sample_noise();
    for (std::size_t i=0;i<80;++i) same(n.data()[i],b.data()[i]);
    m.noise_source=[](const NoiseRequest&){return Noise({1,1,2});};
    EXPECT_THROW(m.sample_noise(),std::invalid_argument);
}
TEST(MPPIInternal, NoiseShapeAndZeroCandidate) {
    MPPI m(track(),options(),2);
    auto n=m.sample_noise();
    EXPECT_EQ(n.shape(),(Noise::Shape{2,20,2}));
    for (std::size_t i=0;i<40;++i) same(n.data()[i],0.);
    auto next=m.sample_noise();
    EXPECT_FALSE(matches_reference(n.at({1,0,0}),next.at({1,0,0})));
}
TEST(MPPIInternal, KnotInterpolationAndScaling) {
    auto n=MPPI::interpolate_noise(batch(fixture().at("knots")),20,.23*.7,1.8);
    check_batch(n,fixture().at("noise"));
    MPPI a(track(),options(),7),b(track(),options(),7);
    auto normal=a.sample_noise(1.,1.,1.);
    auto scaled=b.sample_noise(.7,.23,1.8);
    for (std::size_t i=0;i<80;++i) same(scaled.data()[i],normal.data()[i]*(i%2 ? 1.8 : .23*.7));
}
TEST(MPPIInternal, PurePursuit) {
    MPPI m(track(),options());
    check_array(m.pp_steering_plan(state(fixture().at("state")),.25,fixture().at("idx")),fixture().at("pp"));
}
TEST(MPPIInternal, OffsetAndGroupPriority) {
    const auto& f=fixture();
    MPPI m(track(),options());
    auto st=state(f.at("state"));
    const int idx=f.at("idx");
    check_array(m.pp_steering_plan(st,.25,idx,.6),f.at("left"));
    check_array(m.pp_steering_plan(st,.25,idx,-.6),f.at("right"));
    std::size_t t=0;
    auto guide=[&](double s){same(s,f.at("pp_queries").at(t));return f.at("pp_values").at(t++).get<double>();};
    check_array(m.pp_steering_plan(st,.25,idx,-.6,guide),f.at("group_pp"));
    EXPECT_EQ(t,20u);
}
TEST(MPPIInternal, SpeedProfile) {
    MPPI m(track(),options());
    const int n=track().data().n;
    Array speeds;
    for (int i:{0,int(.95*n*.25),n/2+20,-1}) speeds.push_back(m.speed_profile(i));
    check_array(speeds,fixture().at("speed"));
    auto p=options(); p.profile_dist=1.; p.profile_a_lat=6.;
    MPPI curved(track(),p); EXPECT_LT(curved.speed_profile(0),speeds.front());
}
TEST(MPPIInternal, SequentialFrenetHints) {
    MPPI m(track(),options());
    auto f=m.frenet(scenario_rollout(m).traj,fixture().at("idx"));
    const auto& ref=fixture().at("frenet");
    Errors e;
    check_field(f.s,ref[1],"s",e); check_field(f.d,ref[2],"d",e);
    for (std::size_t k=0;k<2;++k) for (std::size_t t=0;t<20;++t)
        ASSERT_EQ(f.idx.at({k,t}),ref[0][k][t].get<int>());
}
TEST(MPPIInternal, RolloutBranchPriority) {
    for (int mode=0;mode<3;++mode) {
        auto p=options(); p.model_st_substeps=mode==0 ? 0 : 2;
        MPPI m(track(),p); m.obs_mode=mode==2;
        auto r=scenario_rollout(m);
        const auto& ref=fixture().at("models")[mode];
        check_batch(r.traj,ref[0]);
        EXPECT_EQ(r.steer.shape(),(DenseArray<double,2>::Shape{2,20}));
        for (std::size_t k=0;k<2;++k) for (std::size_t t=0;t<20;++t) same(r.steer.at({k,t}),ref[1][k][t]);
    }
}

TEST(MPPIInternal, CommandAccelBraking) {
    auto p=options(); p.model_st_substeps=2;
    MPPI raw(track(),p);
    p.st_cmd_brake=19.02; p.st_cmd_look=6; p.st_cmd_steps=30;
    MPPI cmd(track(),p);
    ModelBatch c({1,20,2});
    for (std::size_t t=0;t<20;++t) { c.at({0,t,0})=0.; c.at({0,t,1})=-1.; }
    auto st=state(fixture().at("state")); st.v=6.;
    const auto eff=cmd.command_accel(c);
    EXPECT_NEAR(eff.at({0,0,1}),-19.02*0.3,1e-9);
    const auto a=raw.rollout(st,0.,c), b=cmd.rollout(st,0.,c), r=cmd.rollout(st,0.,c,false);
    EXPECT_NEAR(a.traj.at({0,1,3}),5.95,1e-9);
    EXPECT_NEAR(b.traj.at({0,1,3}),6.-19.02*0.3*0.05,1e-9);
    for (std::size_t t=0;t<=20;++t) EXPECT_EQ(a.traj.at({0,t,3}),r.traj.at({0,t,3}));
    p.st_cmd_look=0; EXPECT_THROW({MPPI bad(track(),p);},std::invalid_argument);
    p.st_cmd_look=6; p.st_imu=2; EXPECT_THROW({MPPI bad(track(),p);},std::invalid_argument);
    p.st_imu=1; MPPI ok(track(),p); ok.imu(1.,-9.); ok.imu(std::nan(""),0.);
}

Obstacle box(double s,double d) { return {s,s,d,d,0.,0.}; }
TEST(MPPIInternal, SideMemoryFirstUnusedAndOrder) {
    double now=0.; auto p=options(); p.side_hyst=10.;
    MPPI m(track(),p,1,[&]{return now;}); m.idx=0;
    m.update_side_memory({box(1.,-.1),box(1.2,.1)});
    now=.25; m.update_side_memory({box(1.2,.1),box(1.,-.1)});
    ASSERT_EQ(m.side_memory.size(),2u);
    same(m.side_memory[0].sign,1.); same(m.side_memory[1].sign,-1.);
    same(m.side_memory[0].obs.s_start,1.2); same(m.side_memory[1].time,.25);
}
TEST(MPPIInternal, SideMemoryTTL) {
    double now=0.; auto p=options(); p.side_keep_ttl=1.;
    MPPI m(track(),p,0,[&]{return now;}); m.idx=0; m.update_side_memory({box(1.,0.)});
    for (double t:{std::nextafter(1.,0.),1.,std::nextafter(1.,2.)}) {
        now=t; m.update_side_memory({}); EXPECT_EQ(m.side_memory.size(),t<=1. ? 1u : 0u);
    }
}
TEST(MPPIInternal, AssociationAndHysteresisBoundaries) {
    auto p=options(); p.side_hyst=.5;
    MPPI m(track(),p,0,[]{return 0.;}); m.idx=0;
    m.update_side_memory({box(0.,0.)});
    m.update_side_memory({box(0.,.25)});
    same(m.side_memory.at(0).sign,1.);
    m.update_side_memory({box(0.,.26)});
    same(m.side_memory.at(0).sign,-1.);
    m.side_memory.clear(); m.update_side_memory({box(0.,0.)});
    m.update_side_memory({box(0.,.6)});
    EXPECT_EQ(m.side_memory.size(),2u);
    m.side_memory.clear(); m.update_side_memory({box(track().data().length-.1,0.)});
    m.update_side_memory({box(.1,0.)}); EXPECT_EQ(m.side_memory.size(),1u);
    m.update_side_memory({box(.71,0.)}); EXPECT_EQ(m.side_memory.size(),2u);
}
TEST(MPPIInternal, DisappearanceAndPassedDistance) {
    MPPI m(track(),options(),0,[]{return 0.;}); m.idx=0;
    m.update_side_memory({box(-2.,0.)}); m.update_side_memory({});
    EXPECT_EQ(m.side_memory.size(),1u);
    m.idx=1; m.update_side_memory({}); EXPECT_TRUE(m.side_memory.empty());
}
TEST(MPPIInternal, SideMemoryPythonSequence) {
    auto p=options();
    p.side_keep_ttl=1.;
    p.side_hyst=.5;
    // Match the original dataclass margin used by the memory-only oracle.
    p.bounds_margin=MPPIParams{}.bounds_margin;
    double now=0.;
    MPPI m(track(),p,1,[&]{return now;});
    for (const auto& e:fixture().at("memory_events")) {
        now=e.at("now");
        m.idx=e.at("idx").get<int>();
        m.update_side_memory(obstacles(e.at("obs")));
        const auto& expected=e.at("expected");
        ASSERT_EQ(m.side_memory.size(),expected.size());
        for (std::size_t i=0;i<expected.size();++i) {
            const auto& record=m.side_memory[i];
            const auto& o=record.obs;
            EXPECT_EQ(record.sign,expected[i].at("sign").get<double>());
            same(record.time,expected[i].at("t"));
            check_array({o.s_start,o.s_end,o.d_lo,o.d_hi,o.vs,o.vd},expected[i].at("obs"));
        }
    }
}
TEST(MPPIInternal, StageComponentsAndGroupInput) { Errors e; check_stage("group",e); }
TEST(MPPIInternal, TerminalOnlyScalesFinalTracking) { Errors e; check_stage("empty",e); }
TEST(MPPIInternal, SideMaskAndTrackingSubtraction) { Errors e; check_stage("multi",e); check_stage("memory",e); }
TEST(MarginSqueeze, ConstructorValidatesFloorOnlyWhenEnabled) {
    MPPIParams p;
    for (double floor : {0., -.1, .5, double(NAN)}) {
        p.squeeze_floor_d=floor;
        p.margin_squeeze=0;
        EXPECT_NO_THROW((MPPI(track(),p)));
        p.margin_squeeze=1;
        EXPECT_THROW((MPPI(track(),p)),std::invalid_argument);
    }
    p.squeeze_floor_d=p.obs_margin_d;
    EXPECT_NO_THROW((MPPI(track(),p)));
}

TEST(MarginSqueeze, WideCorridorKeepsBothTargets) {
    MPPIParams p; p.margin_squeeze=1; p.obs_margin_d=.4;
    MPPI m(track(),p);
    std::vector<Obstacle> obs{{5.,5.3,-.15,.15,0.,0.}};
    auto margins=m.obstacle_margins(obs);
    EXPECT_EQ(margins.right.values,Array{.4});
    EXPECT_EQ(margins.left.values,Array{.4});
    for (double sign : {-1.,1.}) {
        Field direction(sign);
        auto fixed=costs::side_targets(obs,track().data(),p.half_width,.4,.15,p.bounds_margin,&direction);
        auto adaptive=costs::side_targets(obs,track().data(),p.half_width,.4,.15,p.bounds_margin,&direction,&margins);
        EXPECT_EQ(adaptive.values,fixed.values);
    }
}

TEST(MarginSqueeze, PerObstacleFloorSlackAndCenterTie) {
    TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.03),Array(4,.762));
    MPPIParams p; p.margin_squeeze=1; p.obs_margin_d=.4;
    std::vector<Obstacle> obs{{5.,5.3,-.15,.15,0.,0.},{7.,7.3,-.8,.8,0.,0.}};
    MPPI m(tr,p);
    auto margins=m.obstacle_margins(obs);
    same(margins.right.values.at(0),.162); same(margins.left.values.at(0),.4);
    same(margins.right.values.at(1),.1); same(margins.left.values.at(1),.1);
    auto selected=costs::sample_margins(Field({2,2},{-.2,0.,.2,-.2}),obs,margins);
    ASSERT_EQ(selected.shape,(Shape{2,2,2}));
    const Array expected{.162,.1,.4,.1,.4,.1,.162,.1};
    for (std::size_t i=0;i<expected.size();++i) same(selected.values.at(i),expected[i]);
    p.squeeze_slack=.08;
    same(MPPI(tr,p).obstacle_margins(obs).right.values.at(0),.122);
    auto empty=costs::sample_margins(Field(Shape{2,2}),{},m.obstacle_margins({}));
    EXPECT_EQ(empty.shape,(Shape{2,2,0})); EXPECT_TRUE(empty.values.empty());
}

TEST(MarginSqueeze, LiveCostAndRememberedDirection) {
    TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.03),Array(4,.762));
    MPPIParams p; p.margin_squeeze=1; p.obs_margin_d=.6; p.horizon=1;
    p.side_pref_w=10.; p.side_pref_extra=0.;
    const auto& data=tr.data();
    ModelBatch path({1,2,4});
    const int idx=8;
    for (std::size_t t=0;t<2;++t) {
        path.at({0,t,0})=data.x[idx]+.39*data.sin_psi[idx];
        path.at({0,t,1})=data.y[idx]-.39*data.cos_psi[idx];
        path.at({0,t,2})=data.psi[idx];
    }
    DenseArray<double,2> steer({1,1});
    const auto pos=tr.project(path.at({0,1,0}),path.at({0,1,1}),idx);
    const std::vector<Obstacle> obs{{pos.s+.3,pos.s+.6,-.15,.15,0.,0.}};
    MPPI live(tr,p);
    StageTrace trace;
    const auto live_stage=live.stage_costs(path,steer,idx,obs,&trace);
    auto off=p;
    off.margin_squeeze=0;
    off.squeeze_slack=10.;
    StageTrace off_trace;
    auto fixed=MPPI(tr,off).stage_costs(path,steer,idx,obs,&off_trace);
    EXPECT_EQ(live_stage.ttc.values,fixed.ttc.values);
    EXPECT_EQ(trace.terms.at("bounds_cost").values,off_trace.terms.at("bounds_cost").values);
    const double gap=-.15-pos.d-p.half_width;
    ASSERT_GT(gap,0.); ASSERT_LT(gap,.162);
    same(off_trace.terms.at("obstacle_cost").values[0],p.w_near*std::pow(1.-gap/.6,2));
    same(trace.terms.at("obstacle_cost").values[0],p.w_near*std::pow(1.-gap/.162,2));
    same(trace.terms.at("side_raw").values[0],p.side_pref_w*std::pow(pos.d-(.15+p.half_width+.43),2));

    p.side_keep=1;
    MPPI remembered(tr,p);
    auto empty=remembered.stage_costs(path,steer,idx,{},&trace);
    EXPECT_FALSE(trace.terms.count("side_raw")); same(empty.ttc.values[0],INFINITY);
    remembered.side_memory.push_back({obs[0],-1.,0.});
    auto only_memory=remembered.stage_costs(path,steer,idx,{},&trace);
    EXPECT_FALSE(trace.terms.count("obstacle_cost")); same(only_memory.ttc.values[0],INFINITY);
    same(trace.terms.at("side_raw").values[0],p.side_pref_w*std::pow(pos.d-(-.15-p.half_width-.162),2));
}

TEST(GapClose, NarrowWallGapCountsAsBlocked) {
    TrackGeometry tr({0,4,4,0},{0,0,4,4},Array(4,3.),Array(4,1.03),Array(4,.762));
    const auto& data=tr.data();
    // 조각으로 보인 장애물: 왼쪽 벽까지 0.34 m(기준 0.36 m보다 좁음)면 벽까지 막고, 0.39 m면 그대로 둔다
    auto closed=costs::close_gaps({{5.,5.04,.65,.69,0.,0.},{5.,5.04,.60,.64,0.,0.}},data,.36);
    same(closed[0].d_hi,2.03); same(closed[0].d_lo,.65);
    same(closed[1].d_hi,.64); same(closed[1].d_lo,.60);
    auto right=costs::close_gaps({{5.,5.04,-.50,-.46,0.,0.}},data,.36);
    same(right[0].d_lo,-1.762); same(right[0].d_hi,-.46);
    // 그 틈으로 들어가는 경로: 끄면 충돌 예상이 없고, 켜면 충돌 예상 시간이 나온다
    MPPIParams p; p.horizon=1;
    ModelBatch path({1,2,4});
    const int idx=8;
    for (std::size_t t=0;t<2;++t) {
        path.at({0,t,0})=data.x[idx]-.86*data.sin_psi[idx];
        path.at({0,t,1})=data.y[idx]+.86*data.cos_psi[idx];
        path.at({0,t,2})=data.psi[idx]; path.at({0,t,3})=2.;
    }
    DenseArray<double,2> steer({1,1});
    const auto pos=tr.project(path.at({0,1,0}),path.at({0,1,1}),idx);
    same(pos.d,.86);
    const std::vector<Obstacle> obs{{pos.s+.3,pos.s+.34,.65,.69,0.,0.}};
    EXPECT_TRUE(std::isinf(MPPI(tr,p).stage_costs(path,steer,idx,obs).ttc.values[0]));
    p.gap_close=.05;
    EXPECT_TRUE(std::isfinite(MPPI(tr,p).stage_costs(path,steer,idx,obs).ttc.values[0]));
}

TEST(MPPIInternal, EmptySingleMultipleObstacles) { Errors e; for (auto s:{"empty","single","multi"}) check_stage(s,e); }
TEST(MPPIInternal, SingletonAxes) {
    auto p=options(); p.horizon=p.samples=1; MPPI m(track(),p);
    auto r=m.rollout(state(fixture().at("state")),0.,ModelBatch({1,1,2}));
    auto out=m.stage_costs(r.traj,r.steer,0,{});
    EXPECT_EQ(out.cost.shape,(Shape{1,1})); EXPECT_EQ(out.ttc.shape,out.cost.shape);
    same(out.ttc.values[0],INFINITY);
}
TEST(MPPIInternal, NonfiniteValuesAndInactiveBranches) {
    for (double value:{double(INFINITY),double(-INFINITY),double(NAN)}) same(wrap_angle(value),NAN);
    MPPI m(track(),options());
    auto r=scenario_rollout(m);
    r.traj.at({0,1,2})=NAN;
    auto out=m.stage_costs(r.traj,r.steer,0,{});
    same(out.cost.values[0],NAN); same(out.ttc.values[0],INFINITY);
}
TEST(MPPIInternal, ClearStoredCandidates) { Errors e; handover("clear",e); }
TEST(MPPIInternal, ObstacleStoredCandidates) { Errors e; handover("obstacle",e); }
TEST(MPPIInternal, MaximumErrors) {
    Errors e;
    for (auto name:{"empty","single","multi","group","memory"}) check_stage(name,e);
    for (auto name:{"clear","obstacle"}) handover(name,e);
    for (const auto& [name,value]:e) std::cout<<name<<" "<<std::setprecision(10)<<value<<'\n';
}
} // namespace
