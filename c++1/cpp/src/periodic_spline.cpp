#include "track.hpp"
#include "numeric.hpp"
#include <cmath>

namespace mppi_racer {

// PeriodicSpline 함수는 이주환 담당
PeriodicSpline::PeriodicSpline(const Array& x, const Array& y) {
    const auto n = x.size();
    if (n < 2 || y.size() != n) throw std::invalid_argument("expected paired waypoints");
    knots_.push_back(0.0);
    Array h(n);
    std::vector<Point> slope(n), deriv(n);
    for (std::size_t i = 0; i < n; ++i) {
        const auto j = (i + 1) % n;
        const double dx = x[j] - x[i], dy = y[j] - y[i];
        knots_.push_back(knots_[i] + std::hypot(dx, dy));
        h[i] = knots_.back() - knots_[i];
        if (!std::isfinite(h[i]) || h[i] <= 0)
            throw std::invalid_argument("spline knots must be finite and strictly increasing");
        slope[i] = {dx / h[i], dy / h[i]};
    }

    if (n == 2) {
        // SciPy's three-knot periodic case includes the repeated endpoint.
        for (int c = 0; c < 2; ++c)
            deriv[0][c] = deriv[1][c] = (slope[0][c]/h[0] + slope[1][c]/h[1])
                                         / (1.0/h[0] + 1.0/h[1]);
    } else {
        // Eliminate the final unknown of the cyclic first-derivative system.
        // Solve the condensed tridiagonal system for x, y and its correction column.
        const auto last = n - 1;
        Array diagonal(last), upper(last);
        std::vector<std::array<double, 3>> rhs(last);
        for (std::size_t i = 0; i < last; ++i) {
            const auto prev = (i + n - 1) % n;
            diagonal[i] = 2 * (h[prev] + h[i]);
            upper[i] = h[prev];
            for (int c = 0; c < 2; ++c)
                rhs[i][c] = 3 * (h[i]*slope[prev][c] + h[prev]*slope[i][c]);
        }
        rhs.front()[2] = -h.front();
        rhs.back()[2] = -h[n-3];
        for (std::size_t i = 1; i < last; ++i) {
            const double factor = h[i] / diagonal[i-1];
            diagonal[i] -= factor * upper[i-1];
            for (int c = 0; c < 3; ++c) rhs[i][c] -= factor * rhs[i-1][c];
        }
        for (std::size_t i = last; i-- > 0;) {
            for (int c = 0; c < 3; ++c) {
                if (i+1 < last) rhs[i][c] -= upper[i] * rhs[i+1][c];
                rhs[i][c] /= diagonal[i];
            }
        }
        for (int c = 0; c < 2; ++c) {
            const double a = h[n-2], b = h[last];
            deriv[last][c] = (3*(b*slope[n-2][c] + a*slope[last][c])
                              - a*rhs.front()[c] - b*rhs.back()[c])
                             / (2*(a+b) + a*rhs.front()[2] + b*rhs.back()[2]);
            for (std::size_t i = 0; i < last; ++i)
                deriv[i][c] = rhs[i][c] + deriv[last][c]*rhs[i][2];
        }
    }
    pieces_.resize(n);
    for (std::size_t i = 0; i < n; ++i) {
        auto& piece = pieces_[i];
        piece.a = {x[i], y[i]};
        piece.b = deriv[i];
        for (int c = 0; c < 2; ++c) {
            const double t = (deriv[i][c] + deriv[(i+1)%n][c] - 2*slope[i][c]) / h[i];
            piece.c[c] = (slope[i][c] - deriv[i][c])/h[i] - t;
            piece.d[c] = t/h[i];
        }
    }
}

// evaluate 함수는 이주환 담당
SplineSample PeriodicSpline::evaluate(double s) const {
    if (!std::isfinite(s)) throw std::invalid_argument("nonfinite spline query");
    s = modulo(s, length());
    auto end = std::upper_bound(knots_.begin(), knots_.end()-1, s);
    const auto i = static_cast<std::size_t>(end - knots_.begin() - 1);
    const double z = s - knots_[i], z2 = z*z;
    const auto& p = pieces_[i];
    SplineSample out;
    for (int c = 0; c < 2; ++c) {
        out.position[c] = p.a[c] + p.b[c]*z + p.c[c]*z2 + p.d[c]*(z2*z);
        out.first[c] = p.b[c] + 2*p.c[c]*z + 3*p.d[c]*z2;
        out.second[c] = 2*p.c[c] + 6*p.d[c]*z;
    }
    return out;
}
}  // namespace mppi_racer
