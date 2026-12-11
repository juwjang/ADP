// A B-side translation unit. This target only sees the public include tree.
#include "mppi_racer/interfaces.hpp"
#include "mppi_racer/params.hpp"
#include <type_traits>

namespace mr = mppi_racer;
struct ConsumerPlanner : mr::GroupPlanner {
    std::optional<mr::GroupPlan> plan(double, double, double,
                                      const std::vector<mr::Obstacle>&) override;
    void clear_memory() override;
};
static_assert(!std::is_abstract_v<ConsumerPlanner>);
static_assert(std::is_abstract_v<mr::Planner>);
mr::MPPIResult control_tick(mr::Planner& planner, const mr::State& state,
                            const std::vector<mr::Obstacle>& obstacles) {
    return planner.step(state, obstacles);
}
int main() {
    return mr::MPPIParams{}.horizon == 30 ? 0 : 1;
}
