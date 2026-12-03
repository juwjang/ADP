#include "command.hpp"
#include "model.hpp"
#include <algorithm>
#include <stdexcept>

namespace mppi_racer {

double SteeringObserver::estimate(double now) {
    if (time.has_value()) {
        const double limit = rate * std::max(0.0, now - *time);
        angle += std::min(std::max(target - angle, -limit), limit);
    }
    time = now;
    return angle;
}

void SteeringObserver::command(double new_target, double now) {
    estimate(now);
    target = new_target;
}

double speed_command(double v, double accel, double k_accel, double k_brake, double v_max) {
    const double gain = accel >= 0.0 ? k_accel : k_brake;
    if (gain == 0.0) throw std::domain_error("speed_command: division by zero gain");
    return std::min(std::max(v + accel / gain, 0.0), v_max);
}

double lowpass(double prev, double next, double alpha) {
    return prev + alpha * (next - prev);
}

std::pair<State, double> predict_state(const State& state, double steer_est, double steer_cmd,
                                       double accel, double delay, double wheelbase, double v_max,
                                       double steer_max, double steer_rate_max) {
    if (delay <= 0.0) return {state, steer_est};
    ModelBatch controls({1, 1, 2});
    controls.at({0, 0, 0}) = steer_cmd;
    controls.at({0, 0, 1}) = accel;
    const auto out = rollout_with_steering_lag(state, steer_est, controls, delay,
                                               wheelbase, v_max, steer_max, steer_rate_max);
    return {{out.traj.at({0,1,0}), out.traj.at({0,1,1}), out.traj.at({0,1,2}),
             out.traj.at({0,1,3})}, out.steer.at({0,0})};
}

}  // namespace mppi_racer
