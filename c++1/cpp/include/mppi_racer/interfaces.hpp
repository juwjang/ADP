#pragma once

#include "mppi_racer/types.hpp"
#include <limits>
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
    // 마지막 계획을 그대로 따라갈 때 허용되는 속도 상한(계획이 없거나 모르면 무한대)
    virtual double speed_allow() const { return std::numeric_limits<double>::infinity(); }
};

class Planner {
public:
    virtual ~Planner() = default;
    virtual MPPIResult step(const State& state, const std::vector<Obstacle>& obstacles,
                            bool shift = true, std::optional<double> steer_now = std::nullopt,
                            Profile* profile = nullptr) = 0;
};

}  // namespace mppi_racer
