#pragma once

#include "mppi_racer/group_field.hpp"
#include "mppi_racer/command.hpp"
#include "model.hpp"
#include "track.hpp"

namespace mppi_racer::costs {

Field tracking_cost(const Field& d, const Field& heading_err, double w_d, double w_heading);
Field speed_cost(const Field& v, const Field& v_ref, const Field& kappa, double w_speed,
                 double a_lat_max, double w_alat, std::optional<double> w_under={}, double vref_gain=1.);
Field bounds_cost(const Field& d, const Field& left, const Field& right, double half_width, double margin, double w);
Field wall_hit_cost(const Field& d, const Field& left, const Field& right, double half_width, double margin, double w);
Field lateral_accel_cost(const Field& v, const Field& steer, double wheelbase, double a_lat_max, double w);
struct FootprintExtents { Field s_min, s_max, d_min, d_max; };
FootprintExtents footprint_extents(const Field& heading, double front, double rear, double half_width, double margin);
Field footprint_bounds_cost(const Field& d, const Field& left, const Field& right,
                            const FootprintExtents& ext, double margin, double w, bool hit);
struct Gaps { Field ahead, behind, gap_d; };
Gaps footprint_obstacle_gaps(const Field& s, const Field& d, const Field& t,
                             const std::vector<Obstacle>& obstacles, const TrackGeometry& track,
                             const FootprintExtents& ext);
Gaps obstacle_gaps(const Field& s, const Field& d, const Field& t, const std::vector<Obstacle>& obstacles,
                   const TrackGeometry& track, double half_width, double half_length);
Field obstacle_cost(const Field& ahead, const Field& behind, const Field& gap_d, double margin_s,
                    double margin_d, double w_collision, double w_near, double inflate=0.);
Field obstacle_cost(const Field& ahead, const Field& behind, const Field& gap_d, double margin_s,
                    const Field& margin_d, double w_collision, double w_near, double inflate=0.);
Field time_to_collision(const Field& ahead, const Field& gap_d, const Field& v, const Field& obstacle_vs,
                        const Field* behind=nullptr);
Field ttc_cost(const Field& ttc, double threshold, double w);
Array smoothness_cost(const ModelBatch& controls, Control prev_u, double w_dsteer, double w_daccel);
double shield_speed(double speed_cmd, double min_ttc, double ttc_floor, double safe_speed);
struct SideRoom { Array left, right; };
SideRoom side_room(const std::vector<Obstacle>& obstacles, const Track& track, double bounds_margin);
std::vector<Obstacle> close_gaps(const std::vector<Obstacle>& obstacles, const Track& track, double need);
struct ObstacleMargins { Field right, left; };
Field sample_margins(const Field& d, const std::vector<Obstacle>& obstacles, const ObstacleMargins& margins);
Field side_targets(const std::vector<Obstacle>& obstacles, const Track& track, double half_width,
                   double margin_d, double extra, double bounds_margin, const Field* sign=nullptr,
                   const ObstacleMargins* margins=nullptr);
struct SidePreference { Field cost; Shape mask_shape; std::vector<bool> has; };
SidePreference side_pref_cost(const Field& ahead, const Field& behind, const Field& d, const Array& targets,
                             double window, double w, const Field* lo=nullptr, const Field* hi=nullptr);
}  // namespace mppi_racer::costs
