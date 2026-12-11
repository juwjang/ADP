#include "model.hpp"
#include <cmath>
#include <limits>

namespace mppi_racer {

// uses_dynamic_model 함수는 이주환 담당
bool uses_dynamic_model(double v) { return v >= 0.5; }
// uses_power_limit 함수는 이주환 담당
bool uses_power_limit(double v, double v_switch) { return v > v_switch; }

namespace {
// allocate 함수는 이주환 담당
ModelRollout allocate(const ModelBatch& controls) {
    const auto [k,t,channels] = controls.shape();
    if (channels != 2) throw std::invalid_argument("controls must have shape [K,T,2]");
    if (t == std::numeric_limits<std::size_t>::max()) throw std::length_error("horizon overflow");
    return {ModelBatch({k,t+1,4}), DenseArray<double,2>({k,t})};
}

// store 함수는 이주환 담당
void store(ModelBatch& traj, std::size_t k, std::size_t t, const State& state) {
    traj.at({k,t,0}) = state.x;
    traj.at({k,t,1}) = state.y;
    traj.at({k,t,2}) = state.yaw;
    traj.at({k,t,3}) = state.v;
}

// clip 함수는 이주환 담당
double clip(double value, double low, double high) {
    return std::min(std::max(value,low),high);
}

enum class Kernel { numpy, numba };

// Candidate-local scalar evaluation of model.py's _st_kernel and NumPy equations.
// st_kernel 함수는 이주환 담당
ModelRollout st_kernel(Kernel kernel, State initial, double steer0, const ModelBatch& controls,
                       double dt, double v_max, double steer_max, double rate, int substeps,
                       const STParams& p, std::optional<double> yaw_rate0, std::optional<double> beta0) {
    if (substeps == 0) throw std::invalid_argument("zero ST substeps");
    auto result = allocate(controls);
    const double hs = dt / substeps, length = p.lf + p.lr;
    const double initial_rate = yaw_rate0 ? *yaw_rate0 : initial.v * std::tan(steer0) / length;
    const double initial_beta = beta0 ? *beta0 : std::atan(p.lr * std::tan(steer0) / length);
    for (std::size_t k = 0; k < controls.shape()[0]; ++k) {
        State state = initial;
        double delta = steer0, yaw_rate = initial_rate, beta = initial_beta;
        store(result.traj,k,0,state);
        for (std::size_t t = 0; t < controls.shape()[1]; ++t) {
            const double target = clip(controls.at({k,t,0}), -steer_max, steer_max);
            const double command = clip(controls.at({k,t,1}), -p.a_max, p.a_max);
            for (int sub = 0; sub < substeps; ++sub) {
                const double v = state.v;
                const double sv = clip((target-delta)/hs, -rate, rate);
                double a = command;
                if (uses_power_limit(v,p.v_switch)) {
                    // NumPy guards the denominator; the Numba kernel divides by v.
                    const double denom = kernel == Kernel::numpy ? std::max(v,1e-3) : v;
                    a = std::min(a,p.a_max*p.v_switch/denom);
                }
                const bool dynamic = uses_dynamic_model(v);
                const double heading = (dynamic ? beta : 0.0) + state.yaw;
                const double dx = v*std::cos(heading), dy = v*std::sin(heading);
                double dpsi, drate, dbeta;
                if (dynamic) {
                    const double af = 9.81*p.lr - a*p.h, ar = 9.81*p.lf + a*p.h;
                    dpsi = yaw_rate;
                    drate = -p.mu*p.m/(v*p.inertia*length)
                              * (p.lf*p.lf*p.c_sf*af + p.lr*p.lr*p.c_sr*ar)*yaw_rate
                            + p.mu*p.m/(p.inertia*length)*(p.lr*p.c_sr*ar - p.lf*p.c_sf*af)*beta
                            + p.mu*p.m/(p.inertia*length)*p.lf*p.c_sf*af*delta;
                    dbeta = (p.mu/(v*v*length)*(p.c_sr*ar*p.lr - p.c_sf*af*p.lf) - 1.0)*yaw_rate
                            - p.mu/(v*length)*(p.c_sr*ar + p.c_sf*af)*beta
                            + p.mu/(v*length)*(p.c_sf*af)*delta;
                } else {
                    const double cosine = std::cos(delta);
                    dpsi = v/length*std::tan(delta);
                    drate = a/length*std::tan(delta) + v/(length*(cosine*cosine))*sv;
                    dbeta = 0.0;
                }
                state.x += hs*dx;
                state.y += hs*dy;
                state.yaw += hs*dpsi;
                yaw_rate += hs*drate;
                beta += hs*dbeta;
                delta = clip(delta + hs*sv, -steer_max, steer_max);
                state.v = clip(v + hs*a, 0.0, v_max);
            }
            result.steer.at({k,t}) = delta;
            store(result.traj,k,t+1,state);
        }
    }
    return result;
}
}  // namespace

// rollout_with_steering_lag 함수는 이주환 담당
ModelRollout rollout_with_steering_lag(State initial, double steer0, const ModelBatch& controls,
    double dt, double wheelbase, double v_max, double steer_max, double rate, double understeer) {
    auto result = allocate(controls);
    const double max_step = rate*dt;
    for (std::size_t k = 0; k < controls.shape()[0]; ++k) {
        State state = initial;
        double steer = steer0;
        store(result.traj,k,0,state);
        for (std::size_t t = 0; t < controls.shape()[1]; ++t) {
            const double target = clip(controls.at({k,t,0}), -steer_max, steer_max);
            steer += clip(target-steer, -max_step, max_step);
            result.steer.at({k,t}) = steer;
            state.x += state.v*std::cos(state.yaw)*dt;
            state.y += state.v*std::sin(state.yaw)*dt;
            const double gain = understeer ? std::max(1.0-understeer*state.v,0.5) : 1.0;
            state.yaw += gain*state.v*std::tan(steer)/wheelbase*dt;
            state.v = clip(state.v + controls.at({k,t,1})*dt, 0.0, v_max);
            store(result.traj,k,t+1,state);
        }
    }
    return result;
}

// rollout 함수는 이주환 담당
ModelBatch rollout(State state, const ModelBatch& controls, double dt, double wheelbase,
                   double v_max, double steer_max) {
    return rollout_with_steering_lag(state,0.,controls,dt,wheelbase,v_max,steer_max,
                                     std::numeric_limits<double>::infinity()).traj;
}

// rollout_st 함수는 이주환 담당
ModelRollout rollout_st(State state, double steer0, const ModelBatch& controls, double dt,
    double v_max, double steer_max, double rate, int substeps, const STParams& p,
    std::optional<double> yaw_rate0, std::optional<double> beta0) {
    return st_kernel(Kernel::numpy,state,steer0,controls,dt,v_max,steer_max,rate,substeps,p,yaw_rate0,beta0);
}

// rollout_st_fast 함수는 이주환 담당
ModelRollout rollout_st_fast(State state, double steer0, const ModelBatch& controls, double dt,
    double v_max, double steer_max, double rate, int substeps, const STParams& p,
    std::optional<double> yaw_rate0, std::optional<double> beta0) {
    return st_kernel(Kernel::numba,state,steer0,controls,dt,v_max,steer_max,rate,substeps,p,yaw_rate0,beta0);
}

}  // namespace mppi_racer
