#pragma once

#include "mppi_racer/types.hpp"
#include <optional>
#include <utility>

namespace mppi_racer {

class SteeringObserver {
public:
    // SteeringObserver 함수는 이주환 담당
    explicit SteeringObserver(double rate) : rate(rate) {}

    double estimate(double now);
    void command(double target, double now);
    // target_angle 함수는 이주환 담당
    double target_angle() const { return target; }

protected:
    double rate;
    double angle = 0.0;
    double target = 0.0;
    std::optional<double> time;
};

double speed_command(double v, double accel, double k_accel, double k_brake, double v_max);
double lowpass(double prev, double next, double alpha);
namespace costs {
double shield_command(double v, double v_plan, double safe_speed, int fix=0);
}
std::pair<State, double> predict_state(const State& state, double steer_est, double steer_cmd,
                                       double accel, double delay, double wheelbase, double v_max,
                                       double steer_max, double steer_rate_max);

}  // namespace mppi_racer
