#pragma once

#include "array.hpp"
#include <functional>
#include <optional>

namespace mppi_racer {

using Noise = DenseArray<double, 3>;
struct NoiseRequest {
    std::size_t samples, horizon;
    double steer_scale;
    std::optional<double> sigma_steer, sigma_accel;
};
// A replay provider returns the FINAL [K,T,2] noise for one call (no RNG draw).
using NoiseSource = std::function<Noise(const NoiseRequest&)>;
using Clock = std::function<double()>;  // monotonic seconds, replaceable in tests

}  // namespace mppi_racer
