#pragma once

#include "mppi_racer/command.hpp"
#include "mppi_racer/group_field.hpp"
#include "mppi_racer/interfaces.hpp"
#include "mppi_racer/params.hpp"
#include "mppi_racer/track_geometry.hpp"
#include <cstdint>
#include <functional>
#include <memory>

namespace mppi_racer {

class PlannerRuntime : public Planner {
public:
    using GroupEvaluator = std::function<costs::Field(const GroupPlan&, const costs::Field&)>;
    // Non-owning. Bind once and keep planner and evaluator captures alive across callbacks.
    virtual void bind_group_planner(GroupPlanner& planner, GroupEvaluator evaluate) = 0;
    virtual std::optional<int> current_idx() const = 0;
    virtual double speed_profile(int idx) const = 0;
    // Serialize with other callbacks. A successful update invalidates the projection hint.
    virtual void apply_speed_profile(PreparedSpeedProfile profile) = 0;
    // 운행 중 속도 열 교체(같은 트랙): apply_speed_profile과 달리 투영 힌트를 지킨다. 기본 구현은 apply와 같다.
    virtual void swap_speed_profile(PreparedSpeedProfile profile) { apply_speed_profile(std::move(profile)); }
    // IMU yaw rate (rad/s) and longitudinal acceleration (m/s^2), as they arrive. Default: ignored (see st_imu).
    virtual void imu(double /*yaw_rate*/, double /*accel*/) {}
};

// The node owns the stationary geometry and destroys the planner first.
std::unique_ptr<PlannerRuntime> make_planner(TrackGeometry& geometry, MPPIParams params = {},
                                            std::optional<std::uint64_t> seed = {});

}  // namespace mppi_racer
