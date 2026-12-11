#include "numeric.hpp"
#include <array>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#ifdef __FAST_MATH__
#error MPPI requires IEEE floating-point semantics
#endif

namespace mppi_racer {
// NumPy's contiguous float64 sum: eight accumulators in blocks up to 128.
// numpy_sum 함수는 이주환 담당
double numpy_sum(const double* a,std::size_t n) {
    if (n<8) {
        double result=0.;
        for (std::size_t i=0;i<n;++i) result+=a[i];
        return result;
    }
    if (n>128) {
        const auto half=(n/2)/8*8;
        return numpy_sum(a,half)+numpy_sum(a+half,n-half);
    }
    std::array<double,8> r;
    std::copy_n(a,8,r.begin());
    std::size_t i=8;
    for (;i+8<=n;i+=8) for (std::size_t j=0;j<8;++j) r[j]+=a[i+j];
    double result=((r[0]+r[1])+(r[2]+r[3]))+((r[4]+r[5])+(r[6]+r[7]));
    for (;i<n;++i) result+=a[i];
    return result;
}

// modulo 함수는 이주환 담당
int modulo(int value, int divisor) {
    if (!divisor) throw std::domain_error("zero modulus");
    if (divisor == -1) return 0;
    int r = value % divisor;
    return r && ((r < 0) != (divisor < 0)) ? r + divisor : r;
}

// modulo 함수는 이주환 담당
double modulo(double value, double divisor) {
    if (divisor == 0) throw std::domain_error("zero modulus");
    double r = std::fmod(value, divisor);
    if (r == 0) return std::copysign(0.0, divisor);
    return std::signbit(r) != std::signbit(divisor) ? r + divisor : r;
}

// nearest_even 함수는 이주환 담당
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

// matches_reference 함수는 이주환 담당
bool matches_reference(double actual, double reference) {
    if (std::isnan(reference)) return std::isnan(actual);
    if (!std::isfinite(reference) || !std::isfinite(actual)) return actual == reference;
    return std::abs(actual - reference) <= 1e-12 + 1e-9 * std::abs(reference);
}
}  // namespace mppi_racer
