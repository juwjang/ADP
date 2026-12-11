#include "track.hpp"
#include "numeric.hpp"
#include <cmath>

namespace mppi_racer {
namespace {
// wrapped 함수는 이주환 담당
int wrapped(long long index, int n) {
    return modulo(static_cast<int>(index % n), n);
}

// np.interp uses the other endpoint when nonfinite slopes give a NaN.
// linear 함수는 이주환 담당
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

// squared_distance 함수는 이주환 담당
double squared_distance(const Track& track, int i, double x, double y) {
    const double dx = track.x[i]-x, dy = track.y[i]-y;
    return dx*dx + dy*dy;
}

// subtract 함수는 이주환 담당
Point subtract(Point a, Point b) { return {a[0]-b[0], a[1]-b[1]}; }
// cross 함수는 이주환 담당
double cross(Point a, Point b) { return a[0]*b[1] - a[1]*b[0]; }
}  // namespace

// TrackGeometry 함수는 이주환 담당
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

// prepare_speed_profile 함수는 이주환 담당
PreparedSpeedProfile TrackGeometry::prepare_speed_profile(const Array& waypoint_vx) {
    return PreparedSpeedProfile(*this, resample_speed(waypoint_vx));
}

Array TrackGeometry::resample_speed(const Array& waypoint_vx) const {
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
    return speeds;
}

PreparedSpeedProfile TrackGeometry::prepare_rule_profile(double a_lat, double a_acc, double a_dec, double v_top, const Array& cap) {
    for (double limit : {a_lat, a_acc, a_dec, v_top})
        if (!(std::isfinite(limit) && limit > 0.))
            throw std::invalid_argument("rule profile limits must be finite and positive");
    const auto& tr = track_;
    const std::size_t n = tr.kappa.size();
    if (n < 2 || !(std::isfinite(tr.spacing) && tr.spacing > 0.))
        throw std::invalid_argument("invalid track for a rule profile");
    // 점별 상한(cap)은 비어 있거나 재표본 점 수와 같아야 하고, 0 이상이어야 한다(무한대 = 그 점 상한 없음).
    if (!cap.empty() && cap.size() != n)
        throw std::invalid_argument("rule profile caps must match the resampled track");
    for (double limit : cap)
        if (!(limit >= 0.)) throw std::invalid_argument("rule profile caps must be nonnegative");
    // 점마다 상한: 곡률이 허용하는 속도 sqrt(a_lat/|kappa|), 최고 속도, 점별 상한 중 가장 작은 값(곧은 곳은 곡률 하한 1e-4).
    Array speeds(n);
    for (std::size_t i = 0; i < n; ++i) {
        if (!std::isfinite(tr.kappa[i])) throw std::invalid_argument("nonfinite curvature");
        speeds[i] = std::min(v_top, std::sqrt(a_lat / std::max(std::abs(tr.kappa[i]), 1e-4)));
        if (!cap.empty()) speeds[i] = std::min(speeds[i], cap[i]);
    }
    // 고리를 따라 세 번: 앞 방향으로 가속 한도, 뒤 방향으로 감속 한도를 건다(닫히는 곳 너머까지 전파).
    // 7.319 m/s 위의 모터 가속 한계(9.51*7.319/v)는 v_top 7.4 이하에서 a_acc 5보다 커서 넣지 않았다.
    const double up = 2. * a_acc * tr.spacing, down = 2. * a_dec * tr.spacing;
    for (int loop = 0; loop < 3; ++loop) {
        for (std::size_t i = 0; i < n; ++i) {
            const std::size_t next = (i + 1) % n;
            speeds[next] = std::min(speeds[next], std::sqrt(speeds[i] * speeds[i] + up));
        }
        for (std::size_t j = n; j > 0; --j) {
            const std::size_t i = j - 1, next = j % n;
            speeds[i] = std::min(speeds[i], std::sqrt(speeds[next] * speeds[next] + down));
        }
    }
    return PreparedSpeedProfile(*this, std::move(speeds));
}

// locate 함수는 이주환 담당
int TrackGeometry::locate(double x, double y) const {
    int best = 0;
    double distance = squared_distance(track_, 0, x, y);
    for (int i = 1; i < track_.n; ++i) {
        const double candidate = squared_distance(track_, i, x, y);
        if (candidate < distance) { best = i; distance = candidate; }
    }
    return best;
}

// project 함수는 이주환 담당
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

// s_diff 함수는 이주환 담당
double TrackGeometry::s_diff(double a, double b) const {
    const double half = 0.5 * track_.length;
    return modulo(a-b+half, track_.length) - half;
}

// segments_cross 함수는 이주환 담당
bool segments_cross(Point p, Point q, Point a, Point b) {
    const auto r = subtract(q,p), s = subtract(b,a), ap = subtract(a,p);
    const double denom = cross(r,s);
    if (!(std::abs(denom)>1e-12)) return false;
    const double t = cross(ap,s)/denom, u = cross(ap,r)/denom;
    return t>=0 && t<=1 && u>=0 && u<=1;
}

// segments_cross 함수는 이주환 담당
std::vector<bool> segments_cross(Point p, Point q, const std::vector<Point>& a,
                                 const std::vector<Point>& b) {
    if (a.size() != b.size()) throw std::invalid_argument("unpaired boundary segments");
    std::vector<bool> result(a.size());
    for (std::size_t i = 0; i < a.size(); ++i) result[i] = segments_cross(p,q,a[i],b[i]);
    return result;
}

// sight_distance 함수는 이주환 담당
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
