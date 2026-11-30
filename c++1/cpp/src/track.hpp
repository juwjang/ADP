#pragma once

#include "mppi_racer/track_geometry.hpp"

namespace mppi_racer {

using Point = std::array<double, 2>;
struct SplineSample { Point position, first, second; };

// Periodic piecewise cubic on the cumulative chord-length axis.
class PeriodicSpline {
public:
    PeriodicSpline(const Array& x, const Array& y);
    double length() const { return knots_.back(); }
    SplineSample evaluate(double s) const;
    const Array& knots() const { return knots_; }
private:
    struct Piece { Point a, b, c, d; };
    Array knots_;
    std::vector<Piece> pieces_;
};

bool segments_cross(Point p, Point q, Point a, Point b);
std::vector<bool> segments_cross(Point p, Point q, const std::vector<Point>& a,
                                 const std::vector<Point>& b);
Array sight_distance(const Track& track, double max_dist = 15.0, int k_step = 5);

}  // namespace mppi_racer
