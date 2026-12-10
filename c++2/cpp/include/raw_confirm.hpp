#pragma once
#include "mppi_racer/types.hpp"
#include <optional>
namespace mppi_racer::b {
struct RawConfig {
 int confirm_frames=3;
 double assoc_dist=.5, ttl_s=1, min_size=.15, max_size=.8, bounds_margin=.1, max_gap_s=.1;
};
struct RawCandidate {
 std::array<double,4> obs;
 int n;
 double last,first;
 bool done;
};
class RawConfirmer {
 const Track& track_;
 RawConfig config_;
 std::vector<RawCandidate> candidates_;
 bool valid(const std::array<double,4>&) const;
public:
 explicit RawConfirmer(const Track& track, RawConfig config={});
 // Call once per raw sensor frame, never once per controller tick.
 void update(double time,const std::vector<std::array<double,4>>& detections,
             std::optional<double> car_s=std::nullopt);
 std::vector<Obstacle> confirmed() const;
 // RawConfirmer::candidates 함수는 주성호 담당
 const std::vector<RawCandidate>& candidates() const {return candidates_;}
};
std::vector<Obstacle> merge_obstacles(const std::vector<Obstacle>& published,
 const std::vector<Obstacle>& confirmed,const Track&,double tol_s=1,double tol_d=.7);
}
