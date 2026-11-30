#include "costs.hpp"
#include "numeric.hpp"
#include "mppi_racer/params.hpp"
#include "vector_io.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <map>

namespace {
using namespace mppi_racer;
using namespace mppi_racer::costs;
using vectors::Json;
using Errors = std::map<std::string,double>;
const Json& fixture() {
    static const auto data=vectors::load(COSTS_FIXTURE);
    return data;
}
Field unpack(const Json& j) {
    Array values;
    for (const auto& v:j.at("values")) values.push_back(vectors::number(v));
    return {j.at("shape").get<Shape>(),std::move(values)};
}
Field vector_field(const Array& values) { return {{values.size()},values}; }

TEST(ObstacleGaps, OperatingShapeMatchesBroadcastBitwise) {
    TrackGeometry track({0,4,4,0},{0,0,4,4},Array(4,2.),Array(4,1.),Array(4,1.));
    const double lap = track.data().length;
    const Array times{0.,.125,.25,.375,.5,.625};
    const Array positions{0.,lap-.125,.125,lap/2.,-0.,INFINITY};
    const Array offsets{0.,.125,-.25,-0.,NAN,INFINITY};
    const std::vector<Obstacle> moving{
        {.25,.5,.125,.25,1.,-.5}, {lap-.125,.125,-.25,-.125,-.75,.25},
        {INFINITY,0.,-INFINITY,INFINITY,0.,-0.}, {0.,NAN,0.,.125,INFINITY,NAN}};
    for (std::size_t k : {0,1,4}) for (std::size_t horizon : {0,6}) {
        Field s(Shape{k,horizon}), d(s.shape);
        for (std::size_t i=0; i<s.values.size(); ++i) {
            const auto j=(i+i/horizon)%times.size();
            s.values[i]=positions[j];
            d.values[i]=offsets[j];
        }
        Array ts(times.begin(),times.begin()+horizon);
        for (const auto& obs : {std::vector<Obstacle>{},moving}) {
            SCOPED_TRACE(::testing::Message() << "K=" << k << " T=" << horizon << " M=" << obs.size());
            // [1,T] forces the original broadcast path with the same logical times.
            auto expected=obstacle_gaps(s,d,Field({1,horizon},ts),obs,track,.125,.25);
            auto actual=obstacle_gaps(s,d,Field({horizon},ts),obs,track,.125,.25);
            for (auto member : {&Gaps::ahead,&Gaps::behind,&Gaps::gap_d}) {
                const auto& a=actual.*member;
                const auto& b=expected.*member;
                SCOPED_TRACE(member==&Gaps::ahead ? "ahead" : member==&Gaps::behind ? "behind" : "gap_d");
                ASSERT_EQ(a.shape,(Shape{k,horizon,obs.size()}));
                ASSERT_EQ(a.shape,b.shape);
                ASSERT_EQ(a.values.size(),b.values.size());
                for (std::size_t i=0; i<a.values.size(); ++i) {
                    if (std::isnan(b.values[i])) ASSERT_TRUE(std::isnan(a.values[i])) << i;
                    else ASSERT_EQ(std::memcmp(&a.values[i],&b.values[i],sizeof(double)),0) << i;
                }
            }
            if (k && horizon && !obs.empty()) {
                EXPECT_EQ(actual.ahead.values.front(),0.);
                EXPECT_EQ(actual.gap_d.values.front(),0.);
            }
        }
    }
}

std::vector<Obstacle> obstacles(const Field& f) {
    if (f.shape!=Shape{f.values.size()/6,6}) throw std::invalid_argument("obstacle shape");
    std::vector<Obstacle> result;
    for (std::size_t i=0;i<f.values.size();i+=6) {
        const auto* a=f.values.data()+i;
        result.push_back({a[0],a[1],a[2],a[3],a[4],a[5]});
    }
    return result;
}
ModelBatch batch(const Field& f) {
    ModelBatch u({f.shape.at(0),f.shape.at(1),2});
    if (f.shape.size()!=3 || f.shape[2]!=2) throw std::invalid_argument("control shape");
    for (std::size_t i=0;i<f.shape[0];++i)
        for (std::size_t j=0;j<f.shape[1];++j)
            for (std::size_t c=0;c<2;++c) u.at({i,j,c})=f.values[(i*f.shape[1]+j)*2+c];
    return u;
}
void compare(const std::string& fn,const Field& actual,const Field& expected,Errors& errors) {
    ASSERT_EQ(actual.shape,expected.shape) << fn;
    auto& error=errors[fn];
    for (std::size_t i=0;i<actual.values.size();++i) {
        double a=actual.values[i],r=expected.values[i];
        ASSERT_TRUE(matches_reference(a,r)) << fn << "[" << i << "] " << std::setprecision(17) << a << " vs " << r;
        if (std::isfinite(r)) error=std::max(error,std::abs(a-r));
    }
}

void replay(const Json& call,Errors& errors) {
    const auto fn=call.at("fn").get<std::string>();
    const auto& args=call.at("args");
    const auto& out=call.at("outputs");
    auto f=[&](const char* key){return unpack(args.at(key));};
    auto n=[&](const char* key){return f(key).values.at(0);};
    auto optional=[&](const char* key)->std::optional<Field>{
        if (args.at(key).is_null()) return {};
        return f(key);
    };
    auto check=[&](const Field& actual,int i=0){compare(fn,actual,unpack(out.at(i)),errors);};
    if (fn=="tracking_cost") check(tracking_cost(f("d"),f("heading_err"),n("w_d"),n("w_heading")));
    else if (fn=="speed_cost") {
        std::optional<double> under;
        if (!args.at("w_under").is_null()) under=n("w_under");
        check(speed_cost(f("v"),f("v_ref"),f("kappa"),n("w_speed"),n("a_lat_max"),n("w_alat"),under,n("vref_gain")));
    } else if (fn=="bounds_cost" || fn=="wall_hit_cost") {
        auto op=fn=="bounds_cost" ? bounds_cost : wall_hit_cost;
        check(op(f("d"),f("d_left"),f("d_right"),n("half_width"),n("margin"),n("w")));
    } else if (fn=="obstacle_gaps") {
        const static TrackGeometry tr(fixture().at("circle_x"),fixture().at("circle_y"),
                                      Array(400,3.),Array(400,1.),Array(400,1.));
        auto g=obstacle_gaps(f("s"),f("d"),f("t"),obstacles(f("obstacles")),tr,n("half_width"),n("half_length"));
        check(g.ahead); check(g.behind,1); check(g.gap_d,2);
    } else if (fn=="obstacle_cost") {
        check(obstacle_cost(f("ahead"),f("behind"),f("gap_d"),n("margin_s"),n("margin_d"),
                            n("w_collision"),n("w_near"),n("inflate")));
    } else if (fn=="time_to_collision") {
        auto b=optional("behind");
        check(time_to_collision(f("ahead"),f("gap_d"),f("v"),f("obstacle_vs"),b ? &*b : nullptr));
    } else if (fn=="ttc_cost") check(ttc_cost(f("ttc"),n("threshold"),n("w")));
    else if (fn=="smoothness_cost") {
        auto prev=f("prev_u");
        check(vector_field(smoothness_cost(batch(f("controls")),{prev.values[0],prev.values[1]},n("w_dsteer"),n("w_daccel"))));
    } else if (fn=="shield_speed") check(shield_speed(n("speed_cmd"),n("min_ttc"),n("ttc_floor"),n("safe_speed")));
    else if (fn=="shield_command") check(shield_command(n("v"),n("v_plan"),n("safe_speed"),n("fix")));
    else if (fn=="lateral_accel_cost") check(lateral_accel_cost(f("v"),f("steer"),n("wheelbase"),n("a_lat_max"),n("w")));
    else if (fn=="side_targets" || fn=="side_room") {
        Track tr{};
        const auto& j=args.at("track");
        tr.n=j.at("n"); tr.spacing=j.at("spacing"); tr.d_left=j.at("left").get<Array>(); tr.d_right=j.at("right").get<Array>();
        auto obs=obstacles(f("obstacles"));
        if (fn=="side_room") {
            auto room=side_room(obs,tr,n("bounds_margin"));
            check(vector_field(room.left)); check(vector_field(room.right),1);
        } else {
            auto sign=optional("sign");
            check(side_targets(obs,tr,n("half_width"),n("margin_d"),n("extra"),n("bounds_margin"),sign ? &*sign : nullptr));
        }
    } else if (fn=="side_pref_cost") {
        auto lo=optional("lo"),hi=optional("hi");
        auto side=side_pref_cost(f("ahead"),f("behind"),f("d"),f("targets").values,n("window"),n("w"),
                                 lo ? &*lo : nullptr,hi ? &*hi : nullptr);
        check(side.cost);
        EXPECT_EQ(side.mask_shape,out[1].at("shape").get<Shape>());
        EXPECT_EQ(side.has,out[1].at("values").get<std::vector<bool>>());
    } else FAIL() << fn;
}

void run_case(const std::string& name,Errors& errors) {
    if (name=="default_flag_is_off") {
        EXPECT_TRUE(matches_reference(MPPIParams{}.wall_hit_w,0.));
        return;
    }
    const auto& calls=fixture().at("cases").at(name);
    ASSERT_FALSE(calls.empty());
    for (const auto& call:calls) ASSERT_NO_FATAL_FAILURE(replay(call,errors));
}
class CostReference : public ::testing::TestWithParam<std::string> {};
TEST_P(CostReference, MatchesPython) {
    Errors errors;
    run_case(GetParam(),errors);
}
std::vector<std::string> cases() {
    std::vector<std::string> names;
    for (const auto& item:fixture().at("cases").items()) names.push_back(item.key());
    return names;
}
INSTANTIATE_TEST_SUITE_P(Phase1,CostReference,::testing::ValuesIn(cases()),
    [](const ::testing::TestParamInfo<std::string>& p){return p.param;});

// Existing handover JSON uses nested lists. The schema supplies trailing axes after [].
Field nested(const Json& j,Shape shape) {
    vectors::require_shape(j,shape);
    Array values;
    auto append=[&](const auto& self,const Json& node)->void {
        if (node.is_array()) for (const auto& child:node) self(self,child);
        else values.push_back(vectors::number(node));
    };
    append(append,j);
    return {std::move(shape),std::move(values)};
}
void handover(const std::string& name,Errors& errors) {
    const auto j=vectors::load(std::filesystem::path(VECTOR_DIR)/(name+".json"));
    const auto& input=j.at("input");
    const auto& p=j.at("params");
    const auto& extra=fixture().at("vector_input").at(name);
    const auto& spec=j.at("track_input");
    const std::size_t count=spec.at("theta_count"),k=p.at("samples"),t=p.at("horizon");
    TrackGeometry tr(extra.at("x"),extra.at("y"),Array(count,spec.at("speed")),Array(count,spec.at("boundary")),
                     Array(count,spec.at("boundary")));
    auto obs=obstacles(nested(input.at("obstacles"),{input.at("obstacles").size(),6}));
    const auto candidates=batch(nested(j.at("candidates"),{k,t,2}));
    auto initial=input.at("state").get<Array>();
    auto model=rollout_st({initial[0],initial[1],initial[2],initial[3]},input.at("steer_now"),candidates,
                           p.at("dt"),p.at("v_max"),p.at("steer_max"),p.at("steer_rate_max"),p.at("model_st_substeps"));
    Shape shape{k,t};
    Field s(shape),d(shape),dtrack(shape),heading(shape),speed(shape),before(shape),steer(shape);
    Field vref(shape),kappa(shape),left(shape),right(shape),times(Shape{t});
    auto dref=nested(extra.at("dref"),shape);
    const auto& track=tr.data();
    const double pi=std::acos(-1.);
    const int i0=tr.locate(initial[0],initial[1]);
    for (std::size_t h=0;h<t;++h) times.values[h]=(h+1)*p.at("dt").get<double>();
    for (std::size_t i=0;i<k;++i) {
        int hint=i0;
        for (std::size_t h=0;h<t;++h) {
            auto pos=tr.project(model.traj.at({i,h+1,0}),model.traj.at({i,h+1,1}),hint);
            hint=pos.idx;
            ASSERT_EQ(hint,j.at("projection_indices")[i][h]);
            auto flat=i*t+h;
            s.values[flat]=pos.s; d.values[flat]=pos.d; dtrack.values[flat]=pos.d-dref.values[flat];
            heading.values[flat]=modulo(model.traj.at({i,h+1,2})-track.psi[hint]+pi,2*pi)-pi;
            speed.values[flat]=model.traj.at({i,h+1,3}); before.values[flat]=model.traj.at({i,h,3});
            steer.values[flat]=model.steer.at({i,h});
            vref.values[flat]=track.vx[hint]; kappa.values[flat]=track.kappa[hint];
            left.values[flat]=track.d_left[hint]; right.values[flat]=track.d_right[hint];
        }
    }
    Field stage(shape);
    auto component=[&](const std::string& key,const Field& value,bool add=true){
        compare(key,value,nested(j.at("cost_components").at(key),shape),errors);
        if (add) for (std::size_t i=0;i<stage.values.size();++i) stage.values[i]+=value.values[i];
    };
    component("tracking_cost",tracking_cost(dtrack,heading,p.at("w_d"),p.at("w_heading")));
    const double under=p.at("w_speed_under");
    component("speed_cost",speed_cost(speed,vref,kappa,p.at("w_speed"),p.at("a_lat_max"),p.at("w_alat"),
                                      under<0 ? std::nullopt : std::optional<double>{under},p.at("vref_gain")));
    component("lateral_accel_cost",lateral_accel_cost(before,steer,p.at("wheelbase"),p.at("a_lat_max"),p.at("w_alat_car")));
    component("bounds_cost",bounds_cost(d,left,right,p.at("half_width"),p.at("bounds_margin"),p.at("w_bounds")));
    auto gaps=obstacle_gaps(s,d,times,obs,tr,p.at("half_width"),p.at("half_length"));
    Array vs;
    for (const auto& o:obs) vs.push_back(o.vs);
    auto ttc=time_to_collision(gaps.ahead,gaps.gap_d,speed,vector_field(vs),&gaps.behind);
    compare("time_to_collision",ttc,nested(j.at("ttc"),shape),errors);
    if (!obs.empty()) {
        auto collision=[&](double wc,double wn){
            return obstacle_cost(gaps.ahead,gaps.behind,gaps.gap_d,p.at("obs_margin_s"),p.at("obs_margin_d"),wc,wn,p.at("obs_inflate"));
        };
        component("obstacle_cost",collision(p.at("w_collision"),p.at("w_near")));
        component("obstacle_near",collision(0.,p.at("w_near")),false);
        component("obstacle_collision",collision(p.at("w_collision"),0.),false);
        component("ttc_cost",ttc_cost(ttc,p.at("ttc_threshold"),p.at("w_ttc")));
    }
    compare("stage_costs",stage,nested(j.at("stage_costs"),shape),errors);
    const auto prev=input.at("previous_control").get<Array>();
    auto smooth=smoothness_cost(candidates,{prev[0],prev[1]},p.at("w_dsteer"),p.at("w_daccel"));
    compare("smoothness_cost",vector_field(smooth),nested(j.at("smoothness"),{k}),errors);
    for (std::size_t i=0;i<k;++i) {
        double total=0.;
        for (std::size_t h=0;h<t;++h) total+=stage.values[i*t+h];
        compare("total_costs",total+smooth[i],j.at("total_costs")[i].get<double>(),errors);
    }
    auto mean=nested(j.at("mean_controls"),{t,2});
    mean.shape.insert(mean.shape.begin(),1);
    auto final=rollout_st({initial[0],initial[1],initial[2],initial[3]},input.at("steer_now"),batch(mean),
                          p.at("dt"),p.at("v_max"),p.at("steer_max"),p.at("steer_rate_max"),p.at("model_st_substeps"));
    Field final_s(Shape{t}),final_d(Shape{t}),final_speed(Shape{t});
    int hint=i0;
    for (std::size_t h=0;h<t;++h) {
        auto pos=tr.project(final.traj.at({0,h+1,0}),final.traj.at({0,h+1,1}),hint);
        hint=pos.idx;
        final_s.values[h]=pos.s;
        final_d.values[h]=pos.d;
        final_speed.values[h]=final.traj.at({0,h+1,3});
    }
    auto fg=obstacle_gaps(final_s,final_d,times,obs,tr,p.at("half_width"),p.at("half_length"));
    auto ft=time_to_collision(fg.ahead,fg.gap_d,final_speed,vector_field(vs),&fg.behind);
    const double min_ttc=*std::min_element(ft.values.begin(),ft.values.end()),floor=p.at("ttc_floor");
    compare("time_to_collision",min_ttc,vectors::number(j.at("shield").at("min_ttc")),errors);
    EXPECT_EQ(min_ttc<floor,j.at("shield").at("active").get<bool>());
    const auto speed_cmd=final.traj.at({0,p.at("speed_step").get<std::size_t>(),3});
    compare("shield_speed",shield_speed(speed_cmd,min_ttc,floor,p.at("shield_speed")),
            j.at("shield").at("mppi_speed").get<double>(),errors);
}
TEST(CostReferenceEdges, PerObstacleMasksBeforeReduction) {
    const auto& data=fixture().at("mask_cases");
    // A trailing singleton lets the public reductions expose each obstacle's decision.
    auto ahead=unpack(data.at("ahead")), behind=unpack(data.at("behind")), gap=unpack(data.at("gap"));
    auto speed=unpack(data.at("closing"));
    auto cost=obstacle_cost(ahead,behind,gap,0.25,0.25,1.,0.);
    auto near=obstacle_cost(ahead,behind,gap,0.25,0.25,0.,1.);
    auto ttc=time_to_collision(ahead,gap,speed,0.,&behind);
    auto approach=time_to_collision(ahead,gap,speed,0.);
    ASSERT_EQ(cost.shape,speed.shape);
    for (std::size_t i=0;i<speed.values.size();++i) {
        SCOPED_TRACE(i);
        EXPECT_EQ(cost.values[i]!=0.,data.at("collision")[i].get<bool>());
        EXPECT_EQ(near.values[i]>0.,data.at("near_positive")[i].get<bool>());
        EXPECT_EQ(std::isfinite(approach.values[i]),data.at("approaching")[i].get<bool>());
        EXPECT_EQ(ttc.values[i]==0.,data.at("overlap")[i].get<bool>());
    }
    Field empty(Shape{1,1,0});
    EXPECT_THROW(side_pref_cost(empty,empty,0.,{},1.,1.),std::invalid_argument);
}
TEST(CostVectors, Clear) { Errors errors; handover("clear",errors); }
TEST(CostVectors, Obstacle) { Errors errors; handover("obstacle",errors); }
TEST(CostVectors, Boundaries) {
    auto j=vectors::load(std::filesystem::path(VECTOR_DIR)/"boundaries.json");
    for (const auto& row:j.at("shield_cases")) {
        const double t=row.at("ttc"),floor=j.at("shield_floor");
        EXPECT_EQ(t<floor,row.at("active").get<bool>());
        EXPECT_TRUE(matches_reference(shield_speed(3.,t,floor,1.5),row.at("command")));
    }
}
TEST(CostVectors, ErrorSummary) {
    Errors errors;
    for (const auto& name:cases()) ASSERT_NO_FATAL_FAILURE(run_case(name,errors));
    for (auto name:{"clear","obstacle"}) ASSERT_NO_FATAL_FAILURE(handover(name,errors));
    for (const auto& [key,error]:errors) std::cout<<key<<" "<<std::setprecision(10)<<error<<'\n';
}
}  // namespace
