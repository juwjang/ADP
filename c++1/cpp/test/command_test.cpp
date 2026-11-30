#include "command.hpp"
#include "numeric.hpp"
#include "vector_io.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <map>

namespace {
using namespace mppi_racer;
using vectors::Json;
using Errors = std::map<std::string, double>;

const Json& cases() {
    static const Json data = vectors::load(COMMAND_FIXTURE);
    return data;
}

void check(Errors& errors, const std::string& function, double actual, double expected) {
    EXPECT_TRUE(matches_reference(actual, expected))
        << function << ": " << std::setprecision(17) << actual << " vs " << expected;
    auto& maximum = errors[function];
    maximum = std::max(maximum, std::abs(actual - expected));
}

struct ObserverReplay : SteeringObserver {
    using SteeringObserver::SteeringObserver;
    using SteeringObserver::angle;
    using SteeringObserver::rate;
    using SteeringObserver::time;
};

void check_state(const ObserverReplay& obs, const Json& expected, Errors& errors,
                 const std::string& operation) {
    check(errors, operation, obs.rate, expected.at("rate"));
    check(errors, operation, obs.angle, expected.at("angle"));
    check(errors, operation, obs.target_angle(), expected.at("target"));
    ASSERT_EQ(obs.time.has_value(), !expected.at("time").is_null());
    if (obs.time) check(errors, operation, *obs.time, expected.at("time"));
}

void replay(const Json& data, Errors& errors) {
    const std::string function = data.at("function");
    if (function == "observer") {
        const auto& initial = data.at("initial");
        ObserverReplay obs(initial.at("rate").get<double>());
        check_state(obs, initial, errors, "SteeringObserver.__init__");
        for (const auto& step : data.at("steps")) {
            const double now = step.at("now");
            SCOPED_TRACE(now);
            if (step.at("target").is_null()) {
                check(errors, "estimate", obs.estimate(now), step.at("result"));
                check_state(obs, step.at("state"), errors, "estimate");
            } else {
                obs.command(step.at("target"), now);
                check_state(obs, step.at("state"), errors, "command");
            }
        }
        return;
    }
    for (const auto& row : data.at("rows")) {
        const auto& a = row.at("args");
        const auto& ref = row.at("expected");
        if (function == "speed_command") {
            check(errors, function, speed_command(a[0],a[1],a[2],a[3],a[4]), ref);
        } else if (function == "lowpass") {
            check(errors, function, lowpass(a[0],a[1],a[2]), ref);
        } else {
            ASSERT_EQ(function, "predict_state");
            const auto& s = a[0];
            auto [state, steer] = predict_state({s[0],s[1],s[2],s[3]}, a[1],a[2],a[3],a[4],
                                                a[5],a[6],a[7],a[8]);
            const std::array<double,5> actual{state.x,state.y,state.yaw,state.v,steer};
            for (std::size_t i = 0; i < actual.size(); ++i) check(errors, function, actual[i], ref.at(i));
        }
    }
}

class CommandReference : public ::testing::TestWithParam<std::string> {};
TEST_P(CommandReference, MatchesPython) {
    Errors errors;
    replay(cases().at(GetParam()), errors);
}
std::vector<std::string> names() {
    std::vector<std::string> result;
    for (const auto& item : cases().items()) result.push_back(item.key());
    return result;
}
INSTANTIATE_TEST_SUITE_P(Phase1, CommandReference, ::testing::ValuesIn(names()),
    [](const ::testing::TestParamInfo<std::string>& p) { return p.param; });

TEST(CommandEdges, ZeroAccelerationSelectsAccelGain) {
    // At zero acceleration, the division error distinguishes which gain was used.
    EXPECT_THROW(speed_command(3., 0., 0., 2., 10.), std::domain_error);
    EXPECT_TRUE(matches_reference(speed_command(3., -0., 4., 0., 10.), 3.));
}

TEST(CommandReferenceSummary, MaximumAbsoluteErrors) {
    Errors errors;
    for (const auto& item : cases().items()) {
        SCOPED_TRACE(item.key());
        replay(item.value(), errors);
    }
    for (const auto& [function, error] : errors)
        std::cout << function << " " << std::setprecision(17) << error << '\n';
}
}  // namespace
