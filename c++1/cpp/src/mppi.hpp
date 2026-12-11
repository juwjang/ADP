#pragma once
#include "costs.hpp"
#include "mppi_racer/runtime.hpp"
#include "injection.hpp"
#include <cstdint>
#include <limits>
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
    costs::Field evaluate_checked(const costs::Field& request, const char* path) const;
};
struct StageTrace {
    std::map<std::string,costs::Field> terms;
    std::vector<bool> side_active;
    std::optional<Frenet> projection;
};
struct StageResult { costs::Field cost,ttc; };

struct StepTrace {
    Noise noise{{0,0,2}}, candidates{{0,0,2}};
    StageTrace components;
    costs::Field stages{0.}, ttc{0.};
    Array smoothness, totals, weights;
};

class MPPI : public PlannerRuntime {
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

    // Non-owning B planner; the owner keeps it alive across callbacks.
    void bind_group_planner(GroupPlanner& planner, GroupEvaluator evaluate) override;
    // current_idx 함수는 이주환 담당
    std::optional<int> current_idx() const override { return idx; }
    void apply_speed_profile(PreparedSpeedProfile profile) override;
    void swap_speed_profile(PreparedSpeedProfile profile) override;
    void imu(double yaw_rate,double accel) override;
    MPPIResult step(const State&,const std::vector<Obstacle>&,bool shift=true,
                    std::optional<double> steer_now={},Profile* profile=nullptr) override;
    MPPIResult step_traced(StepTrace&,const State&,const std::vector<Obstacle>&,bool shift=true,
                           std::optional<double> steer_now={},Profile* profile=nullptr);

    Noise sample_noise(double steer_scale=1.,std::optional<double> sigma_steer={},
                       std::optional<double> sigma_accel={});
    static Noise interpolate_noise(Noise knots,std::size_t horizon,double steer_sigma,double accel_sigma);
    Array pp_steering_plan(State state,double steer0,int idx0,double offset=0.,
                           const std::function<double(double)>& dref={}) const;
    double speed_profile(int idx) const override;
    Frenet frenet(const ModelBatch& traj,int idx0) const;
    ModelRollout rollout(State state,double steer_now,const ModelBatch& controls,bool cmd_model=true) const;
    ModelBatch command_accel(const ModelBatch& controls) const;   // st_cmd_brake: see MPPIParams
    void update_side_memory(const std::vector<Obstacle>& obstacles);
    costs::ObstacleMargins obstacle_margins(const std::vector<Obstacle>& obstacles) const;
    StageResult stage_costs(const ModelBatch& traj,const DenseArray<double,2>& steer,int idx0,
                            const std::vector<Obstacle>& obstacles,StageTrace* trace=nullptr,
                            const char* evaluation_path="candidate costs") const;
private:
    MPPIResult run_step(const State&,const std::vector<Obstacle>&,bool,std::optional<double>,Profile*,StepTrace*);
    ModelBatch make_candidates(const State&,double,const Noise&,bool has_obstacles) const;
    GroupPlanner* group_planner_=nullptr;
    bool group_started_=false;
    std::vector<ExtentEntry> extent_mem_;   // grp_extent_mem: the boxes seen
    bool under_off_=false;   // under_slope: this step's plan turns steeply, use the symmetric speed weight
    double vref_cap_=std::numeric_limits<double>::infinity();   // plan_vref: speed reference cap for this step
    GroupEvaluator group_evaluator_;
    std::optional<double> st_obs_t_;   // st_init_obs: time, steer, yaw rate, slip angle of the last step
    double st_obs_d_=0., st_obs_r_=0., st_obs_b_=0.;
    double imu_r_sum_=0., imu_a_sum_=0.; int imu_n_=0; std::optional<double> imu_t_;   // st_imu: since the last step
    double imu_r_=0., imu_a_=0.; bool imu_ok_=false;   // st_imu: this step's measurement
    double prev_cmd_acc_=0.; bool prev_cmd_ok_=false;   // st_cmd_brake: the acceleration the last command gives
    std::optional<std::pair<double,double>> st_init_;   // this step's rollout start (yaw rate, slip angle)
    Clock clock_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> normal_;
};

}  // namespace mppi_racer
