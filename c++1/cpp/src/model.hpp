#pragma once

#include "array.hpp"
#include "mppi_racer/types.hpp"
#include <optional>

namespace mppi_racer {

using ModelBatch = DenseArray<double, 3>;
struct ModelRollout {
    ModelBatch traj;                 // [K,T+1,4], including the initial state
    DenseArray<double, 2> steer;     // [K,T], end-of-step actual angle
};

struct STParams {
    double mu = 1.0489, c_sf = 4.718, c_sr = 5.4562;
    double lf = 0.15875, lr = 0.17145, h = 0.074;
    double m = 3.47, inertia = 0.04712, v_switch = 7.319, a_max = 9.51;
};

bool uses_dynamic_model(double v);
bool uses_power_limit(double v, double v_switch);

ModelRollout rollout_with_steering_lag(State state, double steer0, const ModelBatch& controls,
    double dt, double wheelbase, double v_max, double steer_max, double steer_rate_max,
    double understeer = 0.0);
ModelBatch rollout(State state, const ModelBatch& controls, double dt, double wheelbase,
                   double v_max, double steer_max);

ModelRollout rollout_st(State state, double steer0, const ModelBatch& controls, double dt,
    double v_max, double steer_max, double steer_rate_max, int substeps = 1,
    const STParams& params = {}, std::optional<double> yaw_rate0 = {}, std::optional<double> beta0 = {});
ModelRollout rollout_st_fast(State state, double steer0, const ModelBatch& controls, double dt,
    double v_max, double steer_max, double steer_rate_max, int substeps = 2,
    const STParams& params = {}, std::optional<double> yaw_rate0 = {}, std::optional<double> beta0 = {});

}  // namespace mppi_racer
