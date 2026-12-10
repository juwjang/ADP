#include "cond_decel.hpp"
#include "frenet.hpp"
#include <algorithm>
#include <limits>
namespace mppi_racer::b {
// cond_decel_cap 함수는 주성호 담당
double cond_decel_cap(const Track& tr,double s,double d,
 const std::vector<Obstacle>& obs,double hw,double hl,double a,double margin,double vmin,double window) {
 double cap=std::numeric_limits<double>::infinity();
 for(auto o:obs) {
  double ahead=detail::difference(o.s_start,s,tr)-hl;
  if(ahead<=0)continue;
  double gap=std::max(o.d_lo-d,d-o.d_hi)-hw;
  if(gap>=window)continue;
  cap=std::min(cap,std::sqrt(2*a*std::max(ahead-margin,0.))+vmin);
 }
 return cap;
}
}
