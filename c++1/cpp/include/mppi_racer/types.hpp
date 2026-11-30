#pragma once

#include <array>
#include <vector>

namespace mppi_racer {

using Array = std::vector<double>;
using Trajectory = std::vector<std::array<double, 4>>;  // [T+1, x/y/yaw/v]

struct State { double x, y, yaw, v; };
struct Control { double steer, accel; };
struct Obstacle { double s_start, s_end, d_lo, d_hi, vs, vd; };

struct Track {
    double length, spacing;
    int n;
    Array s, x, y, vx, d_left, d_right, psi, cos_psi, sin_psi, kappa;
};

struct GroupPlan {
    Array knots_s, knots_d;
    std::vector<int> sides;
    double cost;
    int n;
    double car_s;  // Filled by MPPI after plan() succeeds.
};

struct MPPIResult {
    double steer, accel, speed;
    Trajectory traj;
    Array steer_plan;
    double min_ttc;
    bool shield;
    double cost;
};

}  // namespace mppi_racer
