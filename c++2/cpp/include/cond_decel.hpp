#pragma once
#include "mppi_racer/types.hpp"
namespace mppi_racer::b {
double cond_decel_cap(const Track&, double car_s,double car_d,
 const std::vector<Obstacle>&,double half_width,double half_length,
 double a_dec=2.5,double margin=.8,double vmin=1.5,double lat_window=.8);
}
