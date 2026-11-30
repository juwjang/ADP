#include "model.hpp"
#include "numeric.hpp"
#include "vector_io.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace {
using namespace mppi_racer;
using vectors::Json;

const Json& fixture() {
    static const auto data = vectors::load(MODEL_FIXTURE);
    return data;
}

STParams read_params(const Json& params) {
    STParams p;
    if (params.is_null()) return p;
    p.mu = params.value("mu",p.mu);
    p.c_sf = params.value("c_sf",p.c_sf);
    p.c_sr = params.value("c_sr",p.c_sr);
    p.lf = params.value("lf",p.lf);
    p.lr = params.value("lr",p.lr);
    p.h = params.value("h",p.h);
    p.m = params.value("m",p.m);
    p.inertia = params.value("inertia",p.inertia);
    p.v_switch = params.value("v_switch",p.v_switch);
    p.a_max = params.value("a_max",p.a_max);
    return p;
}

ModelBatch read_controls(const Json& input) {
    const auto k = input.size(), t = input.at(0).size();
    vectors::require_shape(input,{k,t,2});
    ModelBatch u({k,t,2});
    for (std::size_t i = 0; i < k; ++i)
        for (std::size_t j = 0; j < t; ++j)
            for (std::size_t c = 0; c < 2; ++c) u.at({i,j,c}) = vectors::number(input[i][j][c]);
    return u;
}

std::optional<double> optional_number(const Json& value) {
    if (value.is_null()) return {};
    return vectors::number(value);
}

ModelRollout replay(const Json& call, const ModelBatch& u) {
    const auto& a = call.at("args");
    const auto& s = a.at("state");
    const State state{s[0],s[1],s[2],s[3]};
    const double dt = a.at("dt"), vmax = a.at("v_max"), limit = a.at("steer_max");
    const auto& name = call.at("fn");
    if (name == "rollout")
        return {rollout(state,u,dt,a.at("wheelbase"),vmax,limit), DenseArray<double,2>({0,0})};
    const double steer = a.at("steer0"), rate = vectors::number(a.at("steer_rate_max"));
    if (name == "rollout_with_steering_lag")
        return rollout_with_steering_lag(state,steer,u,dt,a.at("wheelbase"),vmax,limit,rate,a.at("understeer"));
    if (call.at("default_steps") == true) {
        if (name == "rollout_st") return rollout_st(state,steer,u,dt,vmax,limit,rate);
        return rollout_st_fast(state,steer,u,dt,vmax,limit,rate);
    }
    auto fn = name == "rollout_st" ? rollout_st : rollout_st_fast;
    return fn(state,steer,u,dt,vmax,limit,rate,a.at("substeps"),read_params(a.at("params")),
              optional_number(a.at("yaw_rate0")),optional_number(a.at("beta0")));
}

using Errors = std::array<double,5>;

void check(double actual, double reference, double& maximum) {
    ASSERT_TRUE(matches_reference(actual,reference)) << std::setprecision(17) << actual << " vs " << reference;
    if (std::isfinite(reference)) maximum = std::max(maximum,std::abs(actual-reference));
}

void compare_call(const Json& call, Errors& errors) {
    auto u = read_controls(call.at("args").at("controls"));
    const auto [k,t,channels] = u.shape();
    auto out = replay(call,u);
    ASSERT_EQ(channels,2u);
    ASSERT_EQ(out.traj.shape(),(ModelBatch::Shape{k,t+1,4}));
    vectors::require_shape(call.at("traj"),{k,t+1,4});
    const bool has_steer = !call.at("steer").is_null();
    if (has_steer) {
        ASSERT_EQ(out.steer.shape(),(DenseArray<double,2>::Shape{k,t}));
        vectors::require_shape(call.at("steer"),{k,t});
    }
    if (call.contains("substep_dynamic")) {
        auto fine_call = call;
        const auto steps = call.at("args").at("substeps").get<std::size_t>();
        fine_call["args"]["dt"] = call.at("args").at("dt").get<double>() / steps;
        fine_call["args"]["substeps"] = 1;
        ModelBatch repeated({k,t*steps,2});
        for (std::size_t i = 0; i < k; ++i)
            for (std::size_t j = 0; j < t*steps; ++j)
                for (std::size_t c = 0; c < 2; ++c) repeated.at({i,j,c}) = u.at({i,j/steps,c});
        auto fine = replay(fine_call,repeated);
        for (std::size_t i = 0; i < k; ++i) {
            for (std::size_t j = 0; j < t*steps; ++j) {
                const double v = fine.traj.at({i,j,3});
                ASSERT_EQ(uses_dynamic_model(v),call.at("substep_dynamic")[i][j].get<bool>());
                ASSERT_EQ(uses_power_limit(v,STParams{}.v_switch),call.at("substep_power")[i][j].get<bool>());
                if ((j+1) % steps == 0) {
                    for (std::size_t c = 0; c < 4; ++c)
                        ASSERT_TRUE(matches_reference(out.traj.at({i,(j+1)/steps,c}),fine.traj.at({i,j+1,c})));
                }
            }
        }
    }
    for (std::size_t i = 0; i < k; ++i) {
        for (std::size_t j = 0; j <= t; ++j) {
            SCOPED_TRACE(::testing::Message() << call.at("fn") << " k=" << i << " t=" << j);
            for (std::size_t c = 0; c < 4; ++c) {
                SCOPED_TRACE(c);
                ASSERT_NO_FATAL_FAILURE(check(out.traj.at({i,j,c}),vectors::number(call.at("traj")[i][j][c]),errors[c]));
            }
            if (has_steer && j < t)
                ASSERT_NO_FATAL_FAILURE(check(out.steer.at({i,j}),vectors::number(call.at("steer")[i][j]),errors[4]));
        }
    }
}

class ModelReference : public ::testing::TestWithParam<std::string> {};
TEST_P(ModelReference, MatchesEverySample) {
    Errors errors{};
    const auto& calls = fixture().at("cases").at(GetParam());
    ASSERT_FALSE(calls.empty());
    for (const auto& call : calls) ASSERT_NO_FATAL_FAILURE(compare_call(call,errors));
}

std::vector<std::string> case_names() {
    std::vector<std::string> names;
    for (const auto& item : fixture().at("cases").items()) names.push_back(item.key());
    return names;
}

INSTANTIATE_TEST_SUITE_P(Phase1,ModelReference,::testing::ValuesIn(case_names()),
    [](const ::testing::TestParamInfo<std::string>& info) { return info.param; });

TEST(Model, ErrorSummary) {
    Errors maximum{};
    for (const auto& group : fixture().at("cases").items()) {
        SCOPED_TRACE(group.key());
        for (const auto& call : group.value()) ASSERT_NO_FATAL_FAILURE(compare_call(call,maximum));
    }
    std::cout << "max absolute errors x y yaw v steer:" << std::setprecision(10);
    for (double error : maximum) std::cout << ' ' << error;
    std::cout << "\nfast reference: " << fixture().at("fast_reference") << '\n';
}

TEST(Model, BoundaryPredicates) {
    const double vs = STParams{}.v_switch;
    EXPECT_FALSE(uses_dynamic_model(std::nextafter(.5,0.)));
    EXPECT_TRUE(uses_dynamic_model(.5));
    EXPECT_TRUE(uses_dynamic_model(std::nextafter(.5,1.)));
    EXPECT_FALSE(uses_power_limit(std::nextafter(vs,0.),vs));
    EXPECT_FALSE(uses_power_limit(vs,vs));
    EXPECT_TRUE(uses_power_limit(std::nextafter(vs,10.),vs));
}

TEST(Model, BothSTEntriesWithSameSubstepsAndProperties) {
    for (auto name : {"custom_1","custom_2","rollout_st_fast_matches_numpy_version"}) {
        const auto& calls = fixture().at("cases").at(name);
        auto controls = read_controls(calls[0].at("args").at("controls"));
        auto a = replay(calls[0],controls), b = replay(calls[1],controls);
        ASSERT_EQ(a.traj.shape(),b.traj.shape());
        ASSERT_EQ(a.steer.shape(),b.steer.shape());
        const auto [k,t,c] = a.traj.shape();
        for (std::size_t i = 0; i < k*t*c; ++i)
            ASSERT_TRUE(matches_reference(b.traj.data()[i],a.traj.data()[i]));
        for (std::size_t i = 0; i < k*(t-1); ++i)
            ASSERT_TRUE(matches_reference(b.steer.data()[i],a.steer.data()[i]));
    }
}

TEST(Model, EmptyAxesAndChannelValidation) {
    for (auto shape : {ModelBatch::Shape{0,5,2}, ModelBatch::Shape{3,0,2}}) {
        ModelBatch u(shape);
        auto out = rollout_st({},0.,u,.05,10.,.4,3.);
        EXPECT_EQ(out.traj.shape(),(ModelBatch::Shape{shape[0],shape[1]+1,4}));
        EXPECT_EQ(out.steer.shape(),(DenseArray<double,2>::Shape{shape[0],shape[1]}));
    }
    EXPECT_THROW(rollout({},ModelBatch({1,1,3}),.05,.33,10.,.4),std::invalid_argument);
}

}  // namespace
