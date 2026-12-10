#pragma once
#include "group_planner.hpp"
#include "mppi_racer/group_field.hpp"
#include <limits>
#include <stdexcept>
namespace mppi_racer::b {
// evaluate 함수는 주성호 담당
inline costs::Field evaluate(const GroupPlan& p,const costs::Field& input) {
 std::size_t n=1;
 bool zero=false;for(auto x:input.shape)zero|=x==0;
 if(zero)n=0;else for(auto x:input.shape) {
  if(x>std::numeric_limits<std::size_t>::max()/n)throw std::invalid_argument("shape overflow");
  n*=x;
 }
 if(n!=input.values.size())throw std::invalid_argument("buffer size");
 // Validate knots even when the input contains zero elements.
 dref(p.knots_s,p.knots_d,0);
 Array out;out.reserve(n);for(double x:input.values)out.push_back(dref(p.knots_s,p.knots_d,x));
 return costs::Field(input.shape,std::move(out));
}
}
