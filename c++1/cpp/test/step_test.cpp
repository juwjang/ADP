#include "group_replay.hpp"
#include "mppi.hpp"
#include "command.hpp"
#include "numeric.hpp"
#include "vector_io.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <tuple>

namespace {
using namespace mppi_racer;
using vectors::Json;
const double pi=std::acos(-1.);
struct Comparison {
    std::map<std::string,double> maxima;
    void value(const std::string& field,std::size_t i,double actual,double ref) {
        if (!matches_reference(actual,ref)) {
            std::ostringstream message;
            message<<field<<" flat index "<<i<<std::setprecision(17)<<" expected "<<ref<<" actual "<<actual;
            throw std::runtime_error(message.str());
        }
        auto& error=maxima[field];
        if (std::isfinite(ref)) error=std::max(error,std::abs(actual-ref));
    }
    void array(const std::string& field,const double* actual,const Json& ref,const costs::Shape& shape) {
        vectors::require_shape(ref,shape);
        std::size_t i=0;
        auto visit=[&](const auto& self,const Json& node)->void {
            if (node.is_array()) for (const auto& child:node) self(self,child);
            else { value(field,i,actual[i],vectors::number(node)); ++i; }
        };
        visit(visit,ref);
    }
};
void same(double a,double b) { EXPECT_TRUE(matches_reference(a,b))<<std::setprecision(17)<<a<<" vs "<<b; }
TrackGeometry circle(double speed=3.,double half=1.5,int n=400,int shift=0,bool ellipse=false) {
    Array x(n),y(n),vx(n,speed),width(n,half);
    for (int i=0;i<n;++i) {
        const double a=(2*pi/n)*((i+shift)%n);
        x[i]=(ellipse?14.:10.)*std::cos(a); y[i]=(ellipse?8.:10.)*std::sin(a);
        if (ellipse) {vx[i]=3.+1.5*std::sin(2*a);width[i]=1.5+.3*std::cos(3*a);}
    }
    return TrackGeometry(x,y,vx,width,width);
}
State vehicle(double s=1.,double d=0.,double v=2.) {
    return {(10.-d)*std::cos(s/10.),(10.-d)*std::sin(s/10.),s/10.+pi/2,v};
}
std::vector<Obstacle> obstacles(const Json& json) {
    std::vector<Obstacle> obs;
    for (const auto& o:json) obs.push_back({o[0],o[1],o[2],o[3],o[4],o[5]});
    return obs;
}
Noise read_noise(const Json& json,std::size_t k,std::size_t t) {
    vectors::require_shape(json,{k,t,2});
    Noise noise({k,t,2});
    for (std::size_t i=0;i<k;++i) for (std::size_t j=0;j<t;++j)
        for (std::size_t c=0;c<2;++c) noise.at({i,j,c})=json[i][j][c];
    return noise;
}
MPPIParams params(const Json& j) {
    MPPIParams p;
#include "load_phase1_params.inc"
    return p;
}
using test::ReplayPlanner;
void vector_step(const std::string& name) {
    const auto j=vectors::load(std::filesystem::path(VECTOR_DIR)/(name+".json"));
    const auto extra=vectors::load(STEP_FIXTURE).at(name);
    auto p=params(j.at("params"));
    const auto& spec=j.at("track_input");
    const std::size_t n=spec.at("theta_count"),K=p.samples,T=p.horizon;
    TrackGeometry tr(extra.at("x"),extra.at("y"),Array(n,spec.at("speed")),Array(n,spec.at("boundary")),Array(n,spec.at("boundary")));
    MPPI m(tr,p,1);
    const auto& input=j.at("input");
    Comparison cmp;
    cmp.array("initial_u",m.u.data(),input.at("previous_u"),{T,2});
    Array old{m.prev_u.steer,m.prev_u.accel};
    cmp.array("initial_prev_u",old.data(),input.at("previous_control"),{2});
    auto noise=read_noise(j.at("noise"),K,T);
    int draws=0;
    m.noise_source=[&](const NoiseRequest&){++draws; return noise;};
    std::size_t query=0;
    ReplayPlanner replay;
    if (!extra.at("plan").is_null()) {
        const auto& g=extra.at("plan");
        replay.recorded=GroupPlan{g.at("knots_s"),g.at("knots_d"),g.at("sides"),g.at("cost"),g.at("n"),0.};
        m.bind_group_planner(replay,[&](const GroupPlan& plan,const costs::Field& distances){
            same(plan.car_s,g.at("car_s"));
            const auto& expected=extra.at("queries").at(query++);
            cmp.array("group_relative_s",distances.values.data(),expected.at("s"),distances.shape);
            costs::Field refs(distances.shape);
            const auto& d=expected.at("d");
            if (distances.shape.empty()) refs.values[0]=d;
            else for (std::size_t i=0;i<refs.values.size();++i)
                refs.values[i]=d[i/distances.shape.back()][i%distances.shape.back()];
            return refs;
        });
    }
    auto s=input.at("state");
    auto obs=obstacles(input.at("obstacles"));
    StepTrace trace;
    auto r=m.step_traced(trace,{s[0],s[1],s[2],s[3]},obs,input.at("shift"),input.at("steer_now").get<double>());
    ASSERT_EQ(draws,1); ASSERT_EQ(query,extra.at("queries").size());
    ASSERT_EQ(replay.calls,obs.empty()?0:1);
    if (replay.calls) {
        const auto& arguments = extra.at("plan_input");
        same(replay.observed_s, arguments.at("s"));
        same(replay.observed_d, arguments.at("d"));
        same(replay.observed_v, arguments.at("v"));
        const auto expected_obs = obstacles(arguments.at("obstacles"));
        ASSERT_EQ(replay.observed_obstacles.size(), expected_obs.size());
        for (std::size_t i=0;i<expected_obs.size();++i) {
            const auto& a = replay.observed_obstacles[i];
            const auto& e = expected_obs[i];
            same(a.s_start,e.s_start); same(a.s_end,e.s_end);
            same(a.d_lo,e.d_lo); same(a.d_hi,e.d_hi); same(a.vs,e.vs); same(a.vd,e.vd);
        }
    }
    ASSERT_EQ(trace.noise.shape(),(Noise::Shape{K,T,2}));
    ASSERT_EQ(trace.candidates.shape(),trace.noise.shape());
    cmp.array("noise",trace.noise.data(),j.at("noise"),{K,T,2});
    cmp.array("candidates",trace.candidates.data(),j.at("candidates"),{K,T,2});
    const auto& fr=trace.components.projection.value();
    ASSERT_EQ(fr.idx.shape(),(DenseArray<int,2>::Shape{K,T}));
    vectors::require_shape(j.at("projection_indices"),{K,T});
    for (std::size_t k=0;k<K;++k) for (std::size_t t=0;t<T;++t)
        ASSERT_EQ(fr.idx.at({k,t}),j.at("projection_indices")[k][t].get<int>())<<k<<","<<t;
    auto terms=trace.components.terms;
    if (!obs.empty()) {
        auto gaps=costs::obstacle_gaps(fr.s,fr.d,costs::Field({T},m.times),obs,tr,p.half_width,p.half_length);
        auto component=[&](double wc,double wn){
            return costs::obstacle_cost(gaps.ahead,gaps.behind,gaps.gap_d,p.obs_margin_s,p.obs_margin_d,wc,wn,p.obs_inflate);
        };
        terms.emplace("obstacle_near",component(0.,p.w_near));
        terms.emplace("obstacle_collision",component(p.w_collision,0.));
    }
    ASSERT_EQ(terms.size(),j.at("cost_components").size());
    for (const auto& [key,f]:terms) cmp.array(key,f.values.data(),j.at("cost_components").at(key),f.shape);
    cmp.array("stage_costs",trace.stages.values.data(),j.at("stage_costs"),trace.stages.shape);
    cmp.array("ttc",trace.ttc.values.data(),j.at("ttc"),trace.ttc.shape);
    cmp.array("smoothness",trace.smoothness.data(),j.at("smoothness"),{K});
    cmp.array("total_costs",trace.totals.data(),j.at("total_costs"),{K});
    cmp.array("weights",trace.weights.data(),j.at("weights"),{K});
    same(numpy_sum(trace.weights.data(),K),1.);
    cmp.array("mean_controls",m.u.data(),j.at("mean_controls"),{T,2});
    ASSERT_EQ(r.traj.size(),T+1);
    for (std::size_t i=0;i<=T;++i) cmp.array("trajectory",r.traj[i].data(),j.at("trajectory")[i],{4});
    ASSERT_EQ(r.steer_plan.size(),T);
    cmp.array("steer_plan",r.steer_plan.data(),extra.at("steer_plan"),{T});
    same(r.steer,j.at("mean_controls")[0][0]); same(r.accel,j.at("mean_controls")[0][1]);
    same(m.prev_u.steer,r.steer); same(m.prev_u.accel,r.accel); ASSERT_EQ(*m.idx,extra.at("idx").get<int>());
    same(r.cost,*std::min_element(trace.totals.begin(),trace.totals.end()));
    same(r.min_ttc,vectors::number(j.at("shield").at("min_ttc")));
    EXPECT_EQ(r.shield,j.at("shield").at("active").get<bool>()); same(r.speed,j.at("shield").at("mppi_speed"));
    double v=s[3],lookahead=std::max(r.traj.at(6)[3],0.);
    double final_speed=r.shield ? costs::shield_command(v,lookahead,p.shield_speed) : std::min(lookahead,p.v_max);
    if (!r.shield && v<1.) final_speed=std::max(final_speed,speed_command(v,r.accel,2.5,6.,p.v_max));
    same(final_speed,j.at("final_command").at("speed")); same(lowpass(0.,r.steer,.5),j.at("final_command").at("steer"));
    std::cout<<name;
    for (const auto& [key,val]:cmp.maxima) std::cout<<" "<<key<<"="<<std::setprecision(8)<<val;
    std::cout<<"\n";
}
TEST(StepVector,Clear){vector_step("clear");}
TEST(StepVector,Obstacle){vector_step("obstacle");}
TEST(StepVector,Boundaries){
    const auto j=vectors::load(std::filesystem::path(VECTOR_DIR)/"boundaries.json");
    for(const auto& row:j.at("shield_cases")) {
        const double t=row.at("ttc"),floor=j.at("shield_floor");
        EXPECT_EQ(t<floor,row.at("active").get<bool>()); same(costs::shield_speed(3.,t,floor,1.5),row.at("command"));
    }
}

TEST(Step,ShiftAndPreviousControl) {
    auto tr=circle();
    MPPIParams p; p.samples=1;
    MPPI m(tr,p,0);
    for (std::size_t t=0;t<30;++t) m.u.at({t,1})=t*.1;
    m.prev_u={-.3,-2.};
    StepTrace trace;
    auto r=m.step_traced(trace,vehicle(),{},false);
    same(r.steer_plan[0],-.3+p.steer_rate_max*p.dt);
    same(trace.smoothness[0],p.w_dsteer*.09+p.w_daccel*(4.+29*.01));
    for(std::size_t t=0;t<30;++t) same(m.u.at({t,1}),t*.1);
    m.step(vehicle(),{},true,0.);
    for(std::size_t t=0;t<30;++t) same(m.u.at({t,1}),std::min<std::size_t>(29,t+1)*.1);
}
TEST(Step,ResultAndSeedReproducibility) {
    auto tr=circle();
    MPPI a(tr,{},3),b(tr,{},3);
    Planner& planner=a;
    auto r=planner.step(vehicle(1.,.2),{}),q=b.step(vehicle(1.,.2),{});
    same(r.steer,q.steer); same(r.speed,q.speed);
    EXPECT_LE(std::abs(r.steer),a.params.steer_max); EXPECT_GE(r.speed,0.);
    EXPECT_LE(r.speed,a.params.v_max); EXPECT_FALSE(r.shield); same(r.min_ttc,INFINITY);
    EXPECT_EQ(r.traj.size(),31u);
}
TEST(Step,ProfilingAndReplayDoNotChangeCommandsOrRng) {
    auto tr=circle(); MPPIParams p; p.samples=32;p.horizon=10;
    MPPI a(tr,p,4),b(tr,p,4),fresh(tr,p,4);
    auto zero=[](const NoiseRequest& req){return Noise({req.samples,req.horizon,2});};
    a.noise_source=b.noise_source=zero;
    for(int i=0;i<3;++i) {
        Profile timings{{"stale",42}};
        auto x=a.step(vehicle(),{}),y=b.step(vehicle(),{},true,{},&timings);
        same(x.steer,y.steer);same(x.accel,y.accel);
        for(std::size_t t=0;t<x.traj.size();++t) for(int c=0;c<4;++c) same(x.traj[t][c],y.traj.at(t)[c]);
        ASSERT_EQ(timings.size(),7u); double sum=0.;
        for(auto key:{"prepare_ms","sample_ms","rollout_ms","cost_ms","update_ms","final_ms"}) {
            EXPECT_GE(timings.at(key),0.); sum+=timings.at(key);
        }
        EXPECT_TRUE(sum<=timings.at("total_ms") || matches_reference(sum,timings.at("total_ms")));
    }
    a.noise_source={};
    auto n=a.sample_noise(),ref=fresh.sample_noise();
    for(std::size_t i=0;i<640;++i) same(n.data()[i],ref.data()[i]);
}
TEST(Step,CandidateOverlapAndClipping) {
    auto tr=circle();
    MPPIParams p;p.samples=7;p.horizon=2;p.pp_fraction=.61;p.exploration_fraction=.45;
    p.offset_fraction=.6;p.offset_n=3;p.offset_only_obstacles=1;
    MPPI m(tr,p,0);
    auto noise=[](const NoiseRequest& req){
        Noise n({req.samples,req.horizon,2});
        for(std::size_t k=1;k<req.samples;++k) for(std::size_t t=0;t<req.horizon;++t){
            n.at({k,t,0})=.01*k; n.at({k,t,1})=k==5?100.:.1*k;
        }
        return n;
    };
    State s=vehicle();
    m.noise_source=noise;
    for(bool present:{false,true}) {
        for(std::size_t t=0;t<2;++t){m.u.at({t,0})=.2;m.u.at({t,1})=1.;}
        StepTrace trace;
        m.step_traced(trace,s,present?std::vector<Obstacle>{{4.,5.,-.2,.2,0.,0.}}:std::vector<Obstacle>{},false,0.);
        for(std::size_t k=0;k<7;++k) for(std::size_t t=0;t<2;++t){
            double steer=k>=3 ? m.pp_steering_plan(s,0.,*m.idx)[t] : .2;
            if(present && k>=1 && k<=3) steer=m.pp_steering_plan(s,0.,*m.idx,(double(k)-2)*p.offset_max)[t];
            same(trace.candidates.at({k,t,0}),std::clamp(steer+.01*k,-p.steer_max,p.steer_max));
            same(trace.candidates.at({k,t,1}),std::min(p.a_max,(k<4?1.:0.)+(k==5?100.:.1*k)));
        }
    }
}
TEST(Step,FreshEscapesBraking) {
    auto tr=circle(); MPPIParams p; p.samples=256;p.exploration_fraction=.25;
    MPPI m(tr,p,2026);
    for(std::size_t t=0;t<30;++t) m.u.at({t,1})=-p.a_max;
    m.prev_u.accel=-p.a_max;
    EXPECT_GT(m.step(vehicle(0.,0.,0.),{}).accel,0.);
}
TEST(Step,SingletonGroupAndMemory) {
    auto tr=circle(); MPPIParams p;p.samples=p.horizon=1;p.grp_plan=1;p.side_keep=1;p.side_pref_w=12.;
    MPPI m(tr,p,0,[]{return 0.;});
    std::vector<Obstacle> obs{{3.,3.3,-.2,.2,0.,0.}};
    EXPECT_THROW(m.step(vehicle(),obs),std::logic_error);
    ReplayPlanner b;
    m.bind_group_planner(b,[](const GroupPlan&,const costs::Field& s){return costs::Field(s.shape);});
    auto r=m.step(vehicle(),obs);
    EXPECT_EQ(r.traj.size(),2u); EXPECT_EQ(r.steer_plan.size(),1u); EXPECT_EQ(b.calls,1);
    m.step(vehicle(),{}); EXPECT_EQ(b.clears,1); EXPECT_EQ(m.side_memory.size(),1u);
}

TEST(SpeedProfileUpdate, PreservesStateAndReprojectsOnNextCallback) {
    const Array x{0.,10.,10.,0.}, y{0.,0.,8.,8.}, widths(4, 2.);
    const Array original(4, 2.), updated{1.,1.5,1.25,1.75};
    TrackGeometry track(x,y,original,widths,widths), reference(x,y,updated,widths,widths);
    const auto& dto = track.data();
    auto state_at = [&](int i) { return State{dto.x[i],dto.y[i],dto.psi[i],1.}; };
    struct RememberingGroup : ReplayPlanner {
        std::optional<double> remembered_s;
        std::optional<GroupPlan> plan(double s,double d,double v,const std::vector<Obstacle>& obs) override {
            remembered_s = s;
            return ReplayPlanner::plan(s,d,v,obs);
        }
        void clear_memory() override { remembered_s.reset(); ReplayPlanner::clear_memory(); }
    } group;
    group.recorded = GroupPlan{};
    MPPIParams p;
    p.samples = 7;
    p.horizon = 3;
    p.profile_dist = 0.;
    p.grp_plan = p.side_keep = 1;
    p.side_pref_w = 4.;
    MPPI m(track,p,42,[]{ return 5.; });
    m.bind_group_planner(group, [](const GroupPlan&, const costs::Field& s){ return costs::Field(s.shape); });
    const std::vector<Obstacle> obs{{2.,2.4,-.2,.1,0.,0.}};
    m.step(state_at(0),obs);
    ASSERT_EQ(m.current_idx(), 0);
    ASSERT_TRUE(group.remembered_s);
    ASSERT_TRUE(m.group);
    ASSERT_EQ(m.side_memory.size(), 1u);
    const auto before = m;
    const auto memory = group.remembered_s;

    EXPECT_THROW(track.prepare_speed_profile({1.}), std::invalid_argument);
    EXPECT_THROW(track.prepare_speed_profile({1.,2.,NAN,1.}), std::invalid_argument);
    EXPECT_THROW(m.apply_speed_profile(reference.prepare_speed_profile(updated)), std::invalid_argument);
    auto prepared = track.prepare_speed_profile(updated);
    EXPECT_EQ(m.current_idx(), before.idx);
    EXPECT_EQ(dto.vx, Array(dto.n,2.));
    m.apply_speed_profile(std::move(prepared));
    EXPECT_EQ(&m.track, &track);
    EXPECT_EQ(&m.track.data(), &dto);
    EXPECT_EQ(dto.vx, reference.data().vx);
    EXPECT_FALSE(m.current_idx());
    EXPECT_EQ(group.remembered_s, memory);
    EXPECT_EQ(group.calls, 1);
    EXPECT_EQ(group.clears, 0);
    ASSERT_TRUE(m.group);
    EXPECT_EQ(m.group->car_s, before.group->car_s);
    ASSERT_EQ(m.side_memory.size(), 1u);
    const auto& side = m.side_memory.front();
    const auto& saved = before.side_memory.front();
    EXPECT_EQ(side.sign, saved.sign);
    EXPECT_EQ(side.time, saved.time);
    EXPECT_EQ(std::tie(side.obs.s_start,side.obs.s_end,side.obs.d_lo,side.obs.d_hi,side.obs.vs,side.obs.vd),
              std::tie(saved.obs.s_start,saved.obs.s_end,saved.obs.d_lo,saved.obs.d_hi,saved.obs.vs,saved.obs.vd));
    EXPECT_EQ(m.prev_u.steer, before.prev_u.steer);
    EXPECT_EQ(m.prev_u.accel, before.prev_u.accel);
    ASSERT_EQ(m.u.shape(), before.u.shape());
    EXPECT_TRUE(std::equal(m.u.data(), m.u.data() + 2*p.horizon, before.u.data()));
    auto rng_control = before;
    auto next = m.sample_noise(), expected = rng_control.sample_noise();
    EXPECT_TRUE(std::equal(next.data(), next.data() + 2*p.samples*p.horizon, expected.data()));

    const int far = dto.n/2;
    ASSERT_NE(track.project(dto.x[far],dto.y[far],0).idx, far);
    m.step(state_at(far),{});
    ASSERT_EQ(m.current_idx(), far);
    EXPECT_DOUBLE_EQ(m.speed_profile(*m.current_idx()), dto.vx[far]);
    EXPECT_EQ(group.clears, 1);
    EXPECT_FALSE(group.remembered_s);
    EXPECT_THROW(m.apply_speed_profile(std::move(prepared)), std::invalid_argument);
    EXPECT_EQ(m.current_idx(), far);
    m.step(state_at(far),obs);
    EXPECT_EQ(group.calls, 2);
}

struct EvaluatorPath {
    const char* name;
    const char* diagnostic;
    std::vector<costs::Shape> requests;
    const char* expected_shape;
    std::size_t expected_count;
};
void PrintTo(const EvaluatorPath& path, std::ostream* out) { *out << path.name; }
enum class InvalidResponse { WrongShape, ShortBuffer, LongBuffer };

class GroupEvaluatorResponse : public ::testing::TestWithParam<EvaluatorPath> {
protected:
    void check_rejection(InvalidResponse fault) {
        const auto& path = GetParam();
        auto track = circle();
        MPPIParams p;
        p.samples = 4;
        p.horizon = 3;
        p.grp_plan = 1;
        p.pp_fraction = 0.5;
        ReplayPlanner planner;
        planner.recorded = GroupPlan{};
        MPPI m(track,p,0);
        std::vector<costs::Shape> requests;
        m.bind_group_planner(planner,[&](const GroupPlan&,const costs::Field& request) {
            requests.push_back(request.shape);
            costs::Field response(request.shape);
            if (requests.size() == path.requests.size()) {
                if (fault == InvalidResponse::WrongShape) response.shape = {response.values.size()};
                if (fault == InvalidResponse::ShortBuffer) response.values.pop_back();
                if (fault == InvalidResponse::LongBuffer) response.values.push_back(0.);
            }
            return response;
        });

        std::string expected = std::string("group evaluator (") + path.diagnostic + "): expected ";
        if (fault == InvalidResponse::WrongShape) {
            expected += std::string("shape ") + path.expected_shape + ", got [" +
                        std::to_string(path.expected_count) + "]";
        } else {
            const auto count = fault == InvalidResponse::ShortBuffer ? path.expected_count - 1 : path.expected_count + 1;
            expected += std::to_string(path.expected_count) + " elements, got " + std::to_string(count);
        }
        try {
            m.step(vehicle(),{{3.,3.3,-.2,.2,0.,0.}});
            FAIL() << "step accepted an invalid evaluator response";
        } catch (const std::invalid_argument& error) {
            EXPECT_EQ(expected,error.what());
        }
        EXPECT_EQ(requests,path.requests);
    }
};

TEST_P(GroupEvaluatorResponse, WrongShape) { check_rejection(InvalidResponse::WrongShape); }
TEST_P(GroupEvaluatorResponse, ShortBuffer) { check_rejection(InvalidResponse::ShortBuffer); }
TEST_P(GroupEvaluatorResponse, LongBuffer) { check_rejection(InvalidResponse::LongBuffer); }
INSTANTIATE_TEST_SUITE_P(Step, GroupEvaluatorResponse, ::testing::Values(
    EvaluatorPath{"PPScalar", "PP scalar", {{}}, "{}", 1},
    EvaluatorPath{"Candidates", "candidate costs", {{},{},{},{4,3}}, "[4,3]", 12},
    EvaluatorPath{"Final", "final costs", {{},{},{},{4,3},{1,3}}, "[1,3]", 3}),
    [](const ::testing::TestParamInfo<EvaluatorPath>& info) { return info.param.name; });

TEST(Step,ExtremeAndNonfiniteTotals) {
    auto tr=circle(4.,2.,120); MPPIParams p;p.samples=2;p.horizon=1;p.lam=1e-300;
    const auto expected=vectors::load(STEP_FIXTURE).at("extreme");
    MPPI m(tr,p,4); m.noise_source=[](const NoiseRequest&){Noise n({2,1,2});n.at({1,0,1})=5.;return n;};
    StepTrace t;
    const auto initial=vehicle(0.,0.,2.);
    auto finite=m.step_traced(t,initial,{});
    same(finite.cost,vectors::number(expected[0][0]));
    same(finite.steer,vectors::number(expected[0][1]));same(finite.accel,vectors::number(expected[0][2]));
    int i=0;
    same(*std::max_element(t.weights.begin(),t.weights.end()),1.);
    same(*std::min_element(t.weights.begin(),t.weights.end()),0.);
    for(double w:{double(INFINITY),double(NAN)}) {
        m.params.w_speed=w; auto r=m.step_traced(t,initial,{});++i;
        same(r.cost,vectors::number(expected[i][0]));same(r.steer,vectors::number(expected[i][1]));
        same(r.accel,vectors::number(expected[i][2]));
        same(t.weights[0],NAN);same(t.weights[1],NAN);same(r.steer,NAN);
    }
}
TEST(Step,SteeringLimitsAndLateralAcceleration) {
    auto tr=circle(6.); MPPI m(tr,{},0);auto s=vehicle(1.,.8,6.);
    MPPIResult r;
    for(int i=0;i<5;++i) r=m.step(s,{},true,0.);
    for(std::size_t t=0;t<r.steer_plan.size();++t)
        EXPECT_LT(r.traj[t][3]*r.traj[t][3]*std::abs(std::tan(r.steer_plan[t]))/m.params.wheelbase,m.params.a_lat_max*1.15);
    auto q=m.step(vehicle(1.,1.,2.),{},true,-.3);
    EXPECT_TRUE(std::abs(q.steer_plan[0]+.3)<=m.params.steer_rate_max*m.params.dt ||
                matches_reference(std::abs(q.steer_plan[0]+.3),m.params.steer_rate_max*m.params.dt));
}
TEST(Step,OptionalPpAndOffset) {
    auto tr=circle(); MPPIParams p;p.samples=64;p.horizon=20;
    auto run=[&](MPPIParams config,const std::vector<Obstacle>& obs) {
        MPPI m(tr,config,1); return m.step(vehicle(5.,0.,3.),obs);
    };
    const auto base=run(p,{});
    p.pp_fraction=0.;p.offset_fraction=.5;p.offset_n=4;
    auto empty=run(p,{});
    same(base.steer,empty.steer);same(base.accel,empty.accel);
    EXPECT_TRUE(std::isfinite(run(p,{{5.5,6.5,-.3,.3,0.,0.}}).steer));
    p.pp_fraction=.5;
    EXPECT_TRUE(std::isfinite(run(p,{}).steer));
}
TEST(Step,ShieldAtActualFinalTtc) {
    auto tr=circle(); MPPIParams p;p.samples=p.horizon=1;p.shield_speed=.25;
    auto run=[&] {
        MPPI m(tr,p,1);
        return m.step(vehicle(0.,0.,2.),{{1.5,1.8,-.5,.5,0.,0.}});
    };
    auto base=run();
    ASSERT_TRUE(std::isfinite(base.min_ttc)); ASSERT_GT(base.min_ttc,0.);
    for (double floor:{std::nextafter(base.min_ttc,0.),base.min_ttc,std::nextafter(base.min_ttc,INFINITY)}) {
        p.ttc_floor=floor;auto r=run();
        EXPECT_EQ(r.shield,base.min_ttc<floor);same(r.min_ttc,base.min_ttc);
        same(r.speed,r.shield?p.shield_speed:r.traj.at(1)[3]);
    }
}
TEST(Step,CurvatureAndObstacleFallback) {
    auto tr=circle();MPPIParams p;p.samples=64;p.horizon=20;p.model_st_substeps=2;
    MPPI a(tr,p,4),b(tr,p,4);b.params.obs_fallback=1;
    auto x=a.step(vehicle(),{}),y=b.step(vehicle(),{});same(x.steer,y.steer);same(x.accel,y.accel);
    b.params.sigma_curv_gain=2.; b.params.w_dsteer_curv=5.;
    double scale=0.;std::optional<double> ss;
    b.noise_source=[&](const NoiseRequest& req){scale=req.steer_scale;ss=req.sigma_steer;return Noise({req.samples,req.horizon,2});};
    b.step(vehicle(),{});EXPECT_LT(scale,1.);EXPECT_FALSE(ss);
    b.step(vehicle(),{{4.,4.3,-.2,.2,0.,0.}});EXPECT_TRUE(b.obs_mode);same(scale,1.);same(ss.value(),p.obs_sigma_steer);
}
TEST(Step,SidePreferenceIntegration) {
    auto tr=circle(3.,1.);MPPIParams p;p.samples=256;
    const State s{tr.data().x[5],tr.data().y[5],tr.data().psi[5],3.};
    const double start=tr.data().s[5]+3.;
    auto obs=[&](double lo,double hi){return std::vector<Obstacle>{{start,start+.3,lo,hi,0.,0.}};};
    auto run=[&](double w,int clip,double margin,bool present){
        auto q=p;q.side_pref_w=w;q.side_pref_clip=clip;q.bounds_margin=margin;
        MPPI m(tr,q,3);return m.step(s,present?obs(-.6,-.1):std::vector<Obstacle>{});
    };
    auto off=run(0,0,.1,false),empty=run(20,0,.1,false);
    same(off.cost,empty.cost);same(off.steer,empty.steer);same(off.accel,empty.accel);
    MPPI base(tr,p,3);
    auto default_off=base.step(s,obs(-.6,-.1));
    auto explicit_off=run(0,0,p.bounds_margin,true);
    same(default_off.cost,explicit_off.cost);same(default_off.steer,explicit_off.steer);
    EXPECT_FALSE(matches_reference(default_off.cost,run(20,0,p.bounds_margin,true).cost));
    const auto clip_off=run(30,0,p.bounds_margin,true);
    const auto clipped_narrow=run(30,1,.6,true);
    EXPECT_FALSE(matches_reference(clip_off.cost,clipped_narrow.cost));
    p.side_pref_w=30.; MPPI no_keep(tr,p,3);no_keep.params.side_keep=0;
    auto unchanged=no_keep.step(s,obs(-.6,-.1));
    same(unchanged.cost,clip_off.cost); same(unchanged.steer,clip_off.steer);
    MPPI default_clip(tr,p,3);
    same(default_clip.step(s,obs(-.6,-.1)).cost,clip_off.cost);
    p.side_keep=1;p.side_keep_ttl=1.;p.side_hyst=.3;
    double now=0.; MPPI m(tr,p,3,[&]{return now;});
    m.step(s,obs(-.5,-.1));same(m.side_memory.at(0).sign,1.);
    m.step(s,obs(-.1,.3));same(m.side_memory.at(0).sign,1.);
    m.step(s,obs(.3,.75));same(m.side_memory.at(0).sign,-1.);
    now=.5;m.step(s,{});EXPECT_EQ(m.side_memory.size(),1u);
    now=2.;m.step(s,{});EXPECT_TRUE(m.side_memory.empty());
}
TEST(Step,RotatedEllipseSeam) {
    auto ref=circle(3.,1.5,360,0,true); MPPIParams p;p.samples=128;p.horizon=20;p.pp_fraction=.25;p.speed_profile_mode=2;
    const auto fixture=vectors::load(STEP_FIXTURE);
    const auto noise=read_noise(fixture.at("seam_noise"),128,20);
    for(int i:{3,120,350}) {
        State s{ref.data().x[i],ref.data().y[i],ref.data().psi[i]+.05,3.};
        Array first;
        for(int shift:{0,50,200,300}) {
            auto tr=circle(3.,1.5,360,shift,true);MPPI m(tr,p,7);m.noise_source=[&](const NoiseRequest&){return noise;};auto r=m.step(s,{},true,0.);
            Array vals{r.steer,r.accel,m.speed_profile(*m.idx),r.cost};
            const auto key=std::to_string(i)+"/"+std::to_string(shift);
            const auto& python=fixture.at("seam_outputs").at(key);
            for (std::size_t c=0;c<vals.size();++c) same(vals[c],python.at(c));
            if(!shift) first=vals;
            // Different physical grids: this is the original metamorphic test's bound.
            for(int c=0;c<4;++c) EXPECT_LE(std::abs(vals[c]-first[c]),.002+.02*std::abs(first[c]));
        }
    }
}

enum class Scenario { convergence, boundary, obstacle, staggered, wall, moving };
void plant(Scenario which,int seed,int steps) {
    auto tr=circle(3.,which==Scenario::boundary?1.:1.5);MPPI m(tr,{},seed);
    auto file=std::filesystem::path(STEP_FIXTURE).parent_path()/("plant_knots_"+std::to_string(seed)+".bin");
    std::ifstream stream(file,std::ios::binary);
    m.noise_source=[&](const NoiseRequest& req){
        Noise knots({req.samples,6,2});
        stream.read(reinterpret_cast<char*>(&knots.at({0,0,0})),req.samples*6*2*sizeof(double));
        if(!stream) throw std::runtime_error("missing plant reference knots");
        return MPPI::interpolate_noise(std::move(knots),req.horizon,m.params.sigma_steer*req.steer_scale,m.params.sigma_accel);
    };
    auto s=vehicle(1.,0.,3.);
    std::vector<Obstacle> obs;
    if(which==Scenario::convergence) s=vehicle(1.,.4,1.);
    if(which==Scenario::boundary) s=vehicle(1.,-.7,2.);
    if(which==Scenario::obstacle) obs={{8.,8.3,-.15,.15,0.,0.}};
    if(which==Scenario::staggered) obs={{7.,7.3,-.6,-.1,0.,0.},{10.,10.3,.1,.6,0.,0.}};
    if(which==Scenario::wall) obs={{8.,8.3,-1.5,1.5,0.,0.}};
    if(which==Scenario::moving) obs={{5.,5.3,-1.5,1.5,1.,0.}};
    Projection last{};
    int hint=tr.locate(s.x,s.y);
    for(int i=0;i<steps;++i) {
        SCOPED_TRACE(i);
        auto r=m.step(s,obs);
        ModelBatch u({1,1,2});u.at({0,0,0})=r.steer;u.at({0,0,1})=r.shield?-m.params.a_max:r.accel;
        auto next=rollout(s,u,m.params.dt,m.params.wheelbase,m.params.v_max,m.params.steer_max);
        s={next.at({0,1,0}),next.at({0,1,1}),next.at({0,1,2}),next.at({0,1,3})};
        if(which==Scenario::moving) {obs[0].s_start+=m.params.dt;obs[0].s_end+=m.params.dt;}
        if (which==Scenario::moving) hint=tr.locate(s.x,s.y);
        last=tr.project(s.x,s.y,hint);
        hint=last.idx;
        auto g=costs::obstacle_gaps(last.s,last.d,0.,obs,tr,m.params.half_width,m.params.half_length);
        for(std::size_t j=0;j<obs.size();++j)
            ASSERT_FALSE(std::max(g.ahead.values[j],g.behind.values[j])<0. && g.gap_d.values[j]<0.);
        if(which==Scenario::convergence && i>=100) {ASSERT_LT(std::abs(last.d),.1);ASSERT_LT(std::abs(s.v-3.),.4);}
        if(which==Scenario::boundary) ASSERT_LT(std::abs(last.d),1.-m.params.half_width);
    }
    if(which==Scenario::obstacle) {EXPECT_GT(last.s,9.5);EXPECT_LT(std::abs(last.d),.15);}
    if(which==Scenario::staggered) EXPECT_GT(last.s,12.);
    if(which==Scenario::wall) {EXPECT_LT(s.v,.3);EXPECT_LT(last.s,8.);}
    if(which==Scenario::moving) EXPECT_LT(std::abs(s.v-1.),.6);
}
TEST(StepPlant,Convergence){plant(Scenario::convergence,0,200);}
TEST(StepPlant,Boundary){plant(Scenario::boundary,1,120);}
TEST(StepPlant,Static0){plant(Scenario::obstacle,0,160);}
TEST(StepPlant,Static1){plant(Scenario::obstacle,1,160);}
TEST(StepPlant,Static2){plant(Scenario::obstacle,2,160);}
TEST(StepPlant,Staggered){plant(Scenario::staggered,0,220);}
TEST(StepPlant,Wall){plant(Scenario::wall,0,200);}
TEST(StepPlant,Moving){plant(Scenario::moving,0,200);}
TEST(SpeedProfileUpdate, SwapKeepsTheProjection) {
    // 운행 중 모드 전환(swap): 같은 트랙의 속도 열만 바꾸고 투영 힌트(idx)는 지킨다. 웨이포인트 갱신(apply)은 지금처럼 지운다.
    const Array x{0.,10.,10.,0.}, y{0.,0.,8.,8.}, widths(4, 2.);
    TrackGeometry track(x,y,Array(4,2.),widths,widths), other(x,y,Array(4,2.),widths,widths);
    const auto& dto = track.data();
    MPPIParams p;
    p.samples = 7;
    p.horizon = 3;
    MPPI m(track,p,42,[]{ return 5.; });
    const int at = dto.n/4;
    m.step(State{dto.x[at],dto.y[at],dto.psi[at],1.},{});
    ASSERT_EQ(m.current_idx(), at);
    EXPECT_THROW(m.swap_speed_profile(other.prepare_rule_profile(7.,5.,7.,7.4)), std::invalid_argument);
    auto rule = track.prepare_rule_profile(7.,5.,7.,7.4);
    m.swap_speed_profile(std::move(rule));
    EXPECT_EQ(m.current_idx(), at);
    EXPECT_NE(dto.vx, Array(dto.n,2.));
    EXPECT_THROW(m.swap_speed_profile(std::move(rule)), std::invalid_argument);
    m.swap_speed_profile(track.prepare_speed_profile(Array(4,2.)));
    EXPECT_EQ(dto.vx, Array(dto.n,2.));
    EXPECT_EQ(m.current_idx(), at);
    m.apply_speed_profile(track.prepare_speed_profile(Array(4,2.)));
    EXPECT_FALSE(m.current_idx());
}
} // namespace
