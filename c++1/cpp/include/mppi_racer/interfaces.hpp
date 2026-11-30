#pragma once

#include "mppi_racer/types.hpp"
#include <map>
#include <optional>
#include <string>

namespace mppi_racer {

using Profile = std::map<std::string, double>;  // elapsed milliseconds

class GroupPlanner {
public:
    virtual ~GroupPlanner() = default;
    virtual std::optional<GroupPlan> plan(double car_s, double car_d, double v,
                                          const std::vector<Obstacle>& obstacles) = 0;
    virtual void clear_memory() = 0;
};

class Planner {
public:
    virtual ~Planner() = default;
    virtual MPPIResult step(const State& state, const std::vector<Obstacle>& obstacles,
                            bool shift = true, std::optional<double> steer_now = std::nullopt,
                            Profile* profile = nullptr) = 0;
};

}  // namespace mppi_racer
