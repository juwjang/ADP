#include "numeric.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

#ifdef __FAST_MATH__
#error MPPI requires IEEE floating-point semantics
#endif

namespace mppi_racer {
int modulo(int value, int divisor) {
    if (!divisor) throw std::domain_error("zero modulus");
    if (divisor == -1) return 0;
    int r = value % divisor;
    return r && ((r < 0) != (divisor < 0)) ? r + divisor : r;
}

double modulo(double value, double divisor) {
    if (divisor == 0) throw std::domain_error("zero modulus");
    double r = std::fmod(value, divisor);
    if (r == 0) return std::copysign(0.0, divisor);
    return std::signbit(r) != std::signbit(divisor) ? r + divisor : r;
}

double nearest_even(double value) {
    if (!std::isfinite(value) || std::trunc(value) == value) return value;
    const double low = std::floor(value);
    // Compare distances to the two neighbours (also for inputs just below a tie).
    const double high = low + 1.0;
    const double dl = value - low, dh = high - value;
    double result = dl < dh ? low : high;
    if (dl == dh) result = std::fmod(low, 2.0) == 0 ? low : high;
    return std::copysign(std::abs(result), value);
}

bool matches_reference(double actual, double reference) {
    if (std::isnan(reference)) return std::isnan(actual);
    if (!std::isfinite(reference) || !std::isfinite(actual)) return actual == reference;
    return std::abs(actual - reference) <= 1e-12 + 1e-9 * std::abs(reference);
}
}  // namespace mppi_racer
