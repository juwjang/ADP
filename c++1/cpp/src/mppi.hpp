#pragma once
#include "costs.hpp"
#include "injection.hpp"
#include "mppi_racer/params.hpp"
#include <cstdint>
#include <map>
#include <random>

namespace mppi_racer {

double wrap_angle(double a);
struct Frenet { DenseArray<int,2> idx; costs::Field s,d; };
struct SideRecord { Obstacle obs; double sign,time; };
// Internal evaluation boundary only. B retains ownership of interpolation and planner memory.
struct GroupGuide {
    double car_s;
    std::function<costs::Field(const costs::Field&)> evaluate;
};
struct StageTrace {
    std::map<std::string,costs::Field> terms;
    std::vector<bool> side_active;
};
struct StageResult { costs::Field cost,ttc; };

class MPPI {
public:
    MPPI(const TrackGeometry& geometry, MPPIParams params={}, std::optional<std::uint64_t> seed={},
         Clock clock={});
    const TrackGeometry& track;
    MPPIParams params;
    DenseArray<double,2> u;
    Control prev_u{};
    std::optional<int> idx;
    bool obs_mode=false;
    std::optional<GroupGuide> group;
    Array times;
    std::vector<SideRecord> side_memory;
    NoiseSource noise_source;

    Noise sample_noise(double steer_scale=1.,std::optional<double> sigma_steer={},
                       std::optional<double> sigma_accel={});
    static Noise interpolate_noise(Noise knots,std::size_t horizon,double steer_sigma,double accel_sigma);
    Array pp_steering_plan(State state,double steer0,int idx0,double offset=0.,
                           const std::function<double(double)>& dref={}) const;
    double speed_profile(int idx) const;
    Frenet frenet(const ModelBatch& traj,int idx0) const;
    ModelRollout rollout(State state,double steer_now,const ModelBatch& controls) const;
    void update_side_memory(const std::vector<Obstacle>& obstacles);
    StageResult stage_costs(const ModelBatch& traj,const DenseArray<double,2>& steer,int idx0,
                            const std::vector<Obstacle>& obstacles,StageTrace* trace=nullptr) const;
private:
    Clock clock_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> normal_;
};

}  // namespace mppi_racer
