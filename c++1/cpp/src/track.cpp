#include "track.hpp"
#include "numeric.hpp"
#include <cmath>

namespace mppi_racer {
namespace {
int wrapped(long long index, int n) {
    return modulo(static_cast<int>(index % n), n);
}

// np.interp uses the other endpoint when nonfinite slopes give a NaN.
double linear(const Array& values, const Array& knots, std::size_t i, double s) {
    if (s == knots[i]) return values[i];
    const double next = values[(i+1) % values.size()];
    const double slope = (next - values[i]) / (knots[i+1] - knots[i]);
    double value = slope*(s-knots[i]) + values[i];
    if (std::isnan(value)) {
        value = slope*(s-knots[i+1]) + next;
        if (std::isnan(value) && values[i] == next) return next;
    }
    return value;
}

double squared_distance(const Track& track, int i, double x, double y) {
    const double dx = track.x[i]-x, dy = track.y[i]-y;
    return dx*dx + dy*dy;
}

Point subtract(Point a, Point b) { return {a[0]-b[0], a[1]-b[1]}; }
double cross(Point a, Point b) { return a[0]*b[1] - a[1]*b[0]; }
}  // namespace

TrackGeometry::TrackGeometry(const Array& x, const Array& y, const Array& vx,
                             const Array& left, const Array& right, double spacing) {
    if (vx.size()!=x.size() || left.size()!=x.size() || right.size()!=x.size())
        throw std::invalid_argument("speed and widths must match waypoint count");
    PeriodicSpline spline(x,y);
    auto& tr = track_;
    tr.length = spline.length();
    const double count = nearest_even(tr.length / spacing);
    if (!(count >= 1 && count <= std::numeric_limits<int>::max()))
        throw std::invalid_argument("unrepresentable resampling count");
    tr.n = static_cast<int>(count);
    tr.spacing = tr.length / tr.n;
    const auto& knots = spline.knots();
    waypoint_knots_ = knots;
    std::size_t interval = 0;
    candidates_.resize(tr.n);
    for (int i = 0; i < tr.n; ++i) {
        const double s = i * tr.spacing;
        auto sample = spline.evaluate(s);
        while (interval+1 < x.size() && knots[interval+1] <= s) ++interval;
        tr.s.push_back(s);
        tr.x.push_back(sample.position[0]);
        tr.y.push_back(sample.position[1]);
        tr.vx.push_back(linear(vx, knots, interval, s));
        tr.d_left.push_back(linear(left, knots, interval, s));
        tr.d_right.push_back(linear(right, knots, interval, s));
        const auto& d = sample.first;
        const double psi = std::atan2(d[1], d[0]);
        tr.psi.push_back(psi);
        tr.cos_psi.push_back(std::cos(psi));
        tr.sin_psi.push_back(std::sin(psi));
        tr.kappa.push_back(cross(d, sample.second) / std::pow(std::hypot(d[0],d[1]),3));
        for (int off = -3; off <= 12; ++off)
            candidates_[i][off+3] = wrapped(static_cast<long long>(i)+off, tr.n);
    }
}

PreparedSpeedProfile TrackGeometry::prepare_speed_profile(const Array& waypoint_vx) {
    if (waypoint_vx.size() != waypoint_knots_.size() - 1)
        throw std::invalid_argument("speed profile must match the original waypoint count");
    for (double speed : waypoint_vx)
        if (!std::isfinite(speed)) throw std::invalid_argument("nonfinite waypoint speed");

    Array speeds;
    speeds.reserve(track_.s.size());
    std::size_t interval = 0;
    for (double s : track_.s) {
        while (interval + 1 < waypoint_vx.size() && waypoint_knots_[interval + 1] <= s) ++interval;
        const double speed = linear(waypoint_vx, waypoint_knots_, interval, s);
        if (!std::isfinite(speed)) throw std::invalid_argument("nonfinite resampled speed");
        speeds.push_back(speed);
    }
    return PreparedSpeedProfile(*this, std::move(speeds));
}

int TrackGeometry::locate(double x, double y) const {
    int best = 0;
    double distance = squared_distance(track_, 0, x, y);
    for (int i = 1; i < track_.n; ++i) {
        const double candidate = squared_distance(track_, i, x, y);
        if (candidate < distance) { best = i; distance = candidate; }
    }
    return best;
}

Projection TrackGeometry::project(double x, double y, int hint, int back, int fwd) const {
    const auto& tr = track_;
    const long long first = -static_cast<long long>(back);
    if (first > fwd) throw std::invalid_argument("empty projection window");
    const int center = modulo(hint, tr.n);
    int best = wrapped(center + first, tr.n);
    double distance = squared_distance(tr, best, x, y);
    auto consider = [&](int i) {
        const double next = squared_distance(tr, i, x, y);
        if (next < distance) { best = i; distance = next; }
    };
    if (back == 3 && fwd == 12) {
        for (int i : candidates_[center]) consider(i);
    } else {
        for (auto offset = first+1; offset <= fwd; ++offset) consider(wrapped(center+offset,tr.n));
    }
    const double dx = x-tr.x[best], dy = y-tr.y[best];
    const double along = dx*tr.cos_psi[best] + dy*tr.sin_psi[best];
    return {best, modulo(best*tr.spacing + along, tr.length),
            -dx*tr.sin_psi[best] + dy*tr.cos_psi[best]};
}

double TrackGeometry::s_diff(double a, double b) const {
    const double half = 0.5 * track_.length;
    return modulo(a-b+half, track_.length) - half;
}

bool segments_cross(Point p, Point q, Point a, Point b) {
    const auto r = subtract(q,p), s = subtract(b,a), ap = subtract(a,p);
    const double denom = cross(r,s);
    if (!(std::abs(denom)>1e-12)) return false;
    const double t = cross(ap,s)/denom, u = cross(ap,r)/denom;
    return t>=0 && t<=1 && u>=0 && u<=1;
}

std::vector<bool> segments_cross(Point p, Point q, const std::vector<Point>& a,
                                 const std::vector<Point>& b) {
    if (a.size() != b.size()) throw std::invalid_argument("unpaired boundary segments");
    std::vector<bool> result(a.size());
    for (std::size_t i = 0; i < a.size(); ++i) result[i] = segments_cross(p,q,a[i],b[i]);
    return result;
}

Array sight_distance(const Track& tr, double max_dist, int k_step) {
    if (!k_step) throw std::invalid_argument("zero sight step");
    const double steps = std::trunc(max_dist/tr.spacing);
    if (!(steps >= std::numeric_limits<int>::min() && steps <= std::numeric_limits<int>::max()))
        throw std::invalid_argument("unrepresentable sight horizon");
    const int kmax = static_cast<int>(steps);
    std::vector<Point> left(tr.n), right(tr.n);
    for (int i=0; i<tr.n; ++i) {
        left[i] = {tr.x[i]-tr.sin_psi[i]*tr.d_left[i], tr.y[i]+tr.cos_psi[i]*tr.d_left[i]};
        right[i] = {tr.x[i]+tr.sin_psi[i]*tr.d_right[i], tr.y[i]-tr.cos_psi[i]*tr.d_right[i]};
    }
    Array result(tr.n, kmax*tr.spacing);
    for (int i=0; i<tr.n; ++i) {
        const Point p{tr.x[i],tr.y[i]};
        for (long long k=k_step; k_step>0 && k<=kmax; k+=k_step) {
            const int end = wrapped(i+k,tr.n);
            const Point q{tr.x[end],tr.y[end]};
            bool blocked = false;
            for (long long j=0; j<=k && !blocked; ++j) {
                const int a = wrapped(i+j,tr.n), b = wrapped(i+j+1,tr.n);
                blocked = segments_cross(p,q,left[a],left[b]) || segments_cross(p,q,right[a],right[b]);
            }
            if (blocked) { result[i] = (k-k_step)*tr.spacing; break; }
        }
    }
    return result;
}
}  // namespace mppi_racer
