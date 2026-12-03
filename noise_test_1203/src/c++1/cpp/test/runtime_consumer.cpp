#include "mppi_racer/runtime.hpp"
#include <gtest/gtest.h>

namespace {
using namespace mppi_racer;

struct Group : GroupPlanner {
    std::optional<GroupPlan> plan(double, double, double, const std::vector<Obstacle>&) override {
        return GroupPlan{};
    }
    void clear_memory() override {}
};

TEST(Runtime, PublicConsumer) {
    const Array width(4, 2.);
    TrackGeometry track({0.,10.,10.,0.}, {0.,0.,10.,10.}, Array(4, 2.), width, width);
    Group group;
    MPPIParams p;
    p.samples = 4;
    p.horizon = 3;
    p.grp_plan = 1;
    p.pp_fraction = 0.5;
    auto planner = make_planner(track, p, 123);
    std::vector<costs::Shape> requests;
    planner->bind_group_planner(group, [&](const GroupPlan&, const costs::Field& distances) {
        requests.push_back(distances.shape);
        return costs::Field(distances.shape);
    });
    const auto& tr = track.data();
    const State state{tr.x[0], tr.y[0], tr.psi[0], 1.};
    const auto pos = track.project(state.x, state.y, track.locate(state.x, state.y));
    EXPECT_EQ(pos.idx, 0);
    EXPECT_DOUBLE_EQ(track.s_diff(pos.s, tr.length), 0.);

    SteeringObserver steering(2.);
    steering.command(.25, 0.);
    EXPECT_DOUBLE_EQ(steering.target_angle(), .25);
    const auto predicted = predict_state(state, steering.estimate(.1), steering.target_angle(),
                                         0., 0., p.wheelbase, p.v_max, p.steer_max, p.steer_rate_max);
    EXPECT_DOUBLE_EQ(predicted.second, .2);
    EXPECT_FALSE(planner->current_idx());
    auto result = planner->step(predicted.first, {{2.,2.5,-.2,.2,0.,0.}}, false, predicted.second);
    EXPECT_EQ(requests, (std::vector<costs::Shape>{{},{},{},{4,3},{1,3}}));
    ASSERT_EQ(planner->current_idx(), pos.idx);
    EXPECT_DOUBLE_EQ(planner->speed_profile(pos.idx), 2.);
    EXPECT_DOUBLE_EQ(lowpass(0., result.steer, 1.), result.steer);
    EXPECT_DOUBLE_EQ(speed_command(1., 2., 2., 4., 5.), 2.);
    EXPECT_DOUBLE_EQ(costs::shield_command(2., 3., 1.), 1.);

    planner->apply_speed_profile(track.prepare_speed_profile(Array(4, 1.)));
    EXPECT_FALSE(planner->current_idx());
    EXPECT_DOUBLE_EQ(planner->speed_profile(pos.idx), 1.);
}
}  // namespace
