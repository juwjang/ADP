#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace mppi_racer {

using Array = std::vector<double>;
using Trajectory = std::vector<std::array<double, 4>>;  // [T+1, x/y/yaw/v]

struct State { double x, y, yaw, v; };
struct Control { double steer, accel; };
struct Obstacle { double s_start, s_end, d_lo, d_hi, vs, vd; };

struct Track {
    double length, spacing;
    int n;
    Array s, x, y, vx, d_left, d_right, psi, cos_psi, sin_psi, kappa;
};

struct GroupPlan {
    Array knots_s, knots_d;
    std::vector<int> sides;
    double cost;
    int n;
    double car_s;  // Filled by MPPI after plan() succeeds.
    std::vector<int> obs_idx;  // sides[i] is for obstacles[obs_idx[i]] of the list handed to plan() (empty: not known)
};

// grp_sliver_mppi: a box narrower in d than w (a box not fully seen yet) that the plan passes on one side is grown to
// w toward the other side, so the MPPI costs see no way past it on the side the plan did not choose. The chosen
// side keeps its gap. Returns a copy; w <= 0 or a plan without obstacle indices changes nothing.
inline std::vector<Obstacle> grow_slivers(const std::vector<Obstacle>& obs, const GroupPlan& g, double w) {
    std::vector<Obstacle> out(obs);
    if (!(w > 0.) || g.obs_idx.size() != g.sides.size()) return out;
    for (std::size_t j = 0; j < g.sides.size(); ++j) {
        const int i = g.obs_idx[j];
        if (i < 0 || std::size_t(i) >= out.size() || g.sides[j] == 0) continue;
        auto& o = out[std::size_t(i)];
        if (!(o.d_hi - o.d_lo < w)) continue;
        if (g.sides[j] > 0) o.d_lo = std::min(o.d_lo, o.d_hi - w);
        else o.d_hi = std::max(o.d_hi, o.d_lo + w);
    }
    return out;
}

struct MPPIResult {
    double steer, accel, speed;
    Trajectory traj;
    Array steer_plan;
    double min_ttc;
    bool shield;
    double cost;
};

}  // namespace mppi_racer

namespace mppi_racer {
// grp_extent_mem: a box (static within a lap) seen whole and later only in part (a face, a sliver) keeps the union of
// what was seen. A box whose centre is within 0.6 m in s and in d of a remembered one is widened to the union, unless
// the union passes cap in s or in d (perception running a box into a wall or another box). The memory then holds the
// boxes as merged; an entry not seen again for more than keep calls is dropped. only > 0: only a box narrower in d than
// only (a box not fully seen yet) is returned merged; a box seen whole is returned as seen (the memory still widens).
struct ExtentEntry { Obstacle o; int age; };
inline std::vector<Obstacle> merge_extents(std::vector<ExtentEntry>& mem, const std::vector<Obstacle>& obs, int keep, double cap, double only = 0.) {
    const auto near = [](const Obstacle& a, const Obstacle& b) {
        return std::abs(.5 * (a.s_start + a.s_end) - .5 * (b.s_start + b.s_end)) < .6 &&
               std::abs(.5 * (a.d_lo + a.d_hi) - .5 * (b.d_lo + b.d_hi)) < .6;
    };
    for (auto& m : mem) ++m.age;
    std::vector<Obstacle> out(obs);
    for (auto& o : out)
        for (const auto& m : mem) {
            if (m.age > keep || !near(o, m.o)) continue;
            const double lo = std::min(o.d_lo, m.o.d_lo), hi = std::max(o.d_hi, m.o.d_hi);
            const double s0 = std::min(o.s_start, m.o.s_start), s1 = std::max(o.s_end, m.o.s_end);
            if (hi - lo > cap || s1 - s0 > cap) continue;
            o.d_lo = lo; o.d_hi = hi; o.s_start = s0; o.s_end = s1;
        }
    std::vector<ExtentEntry> next;
    for (const auto& o : out) next.push_back({o, 0});
    if (only > 0.)
        for (std::size_t i = 0; i < out.size(); ++i)
            if (!(obs[i].d_hi - obs[i].d_lo < only)) out[i] = obs[i];
    for (const auto& m : mem) {
        if (m.age > keep) continue;
        bool seen = false;
        for (const auto& o : out) if (near(o, m.o)) { seen = true; break; }
        if (!seen) next.push_back(m);
    }
    mem.swap(next);
    return out;
}
}  // namespace mppi_racer
