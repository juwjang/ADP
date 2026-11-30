#pragma once

#include "mppi_racer/interfaces.hpp"

namespace mppi_racer::test {
// Test-only B boundary shared by the single-step and callback sequence tests.
struct ReplayPlanner : GroupPlanner {
    std::optional<GroupPlan> recorded;
    int calls=0, clears=0;
    double observed_s=0., observed_d=0., observed_v=0.;
    std::vector<Obstacle> observed_obstacles;
    std::optional<GroupPlan> plan(double s,double d,double v,const std::vector<Obstacle>& obs) override {
        ++calls; observed_s=s; observed_d=d; observed_v=v; observed_obstacles=obs; return recorded;
    }
    void clear_memory() override {++clears;}
};
} // namespace mppi_racer::test
