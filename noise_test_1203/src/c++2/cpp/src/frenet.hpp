#pragma once
#include "mppi_racer/types.hpp"
#include <cmath>
namespace mppi_racer::b::detail {
inline double modulo(double a,double n) {return a-n*std::floor(a/n);}
inline double difference(double a,double b,const Track& t) {
 return modulo(a-b+t.length/2,t.length)-t.length/2;
}
inline double round_even(double a) {
 double f=std::floor(a),r=a-f;
 return f+(r>.5 || (r==.5 && std::fmod(f,2)!=0));
}
inline std::size_t index(double s,const Track& t) {
 return static_cast<std::size_t>(modulo(round_even(s/t.spacing),t.n));
}
}
