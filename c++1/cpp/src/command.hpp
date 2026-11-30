#pragma once

#include "mppi_racer/types.hpp"
#include <optional>
#include <utility>

namespace mppi_racer {

class SteeringObserver {
public:
    explicit SteeringObserver(double rate) : rate(rate) {}

    double estimate(double now);
    void command(double target, double now);

    double rate;
    double angle = 0.0;
    double target = 0.0;
    std::optional<double> time;
};

double speed_command(double v, double accel, double k_accel, double k_brake, double v_max);
double lowpass(double prev, double next, double alpha);
std::pair<State, double> predict_state(const State& state, double steer_est, double steer_cmd,
                                       double accel, double delay, double wheelbase, double v_max,
                                       double steer_max, double steer_rate_max);

}  // namespace mppi_racer
