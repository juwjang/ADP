#include <cmath>
#include "group_evaluator.hpp"
#include <gtest/gtest.h>
using namespace mppi_racer;
TEST(Boundary, ShapesAndBuffers) {
 GroupPlan p{{0,1,2},{0,1,0},{},0,0,0};
 for(costs::Shape shape:std::vector<costs::Shape>{{},{1,1},{1,3},{3,1},{0,3}}) {
  std::size_t n=1;for(auto x:shape)n*=x;
  costs::Field f(shape,Array(n,.5));
  auto out=b::evaluate(p,f);EXPECT_EQ(out.shape,shape);EXPECT_EQ(out.values.size(),n);
  for(auto x:out.values)EXPECT_NEAR(x,.5,1e-12);
  f.values.push_back(1);EXPECT_THROW(b::evaluate(p,f),std::invalid_argument);
  if(n){f.values.resize(n-1);EXPECT_THROW(b::evaluate(p,f),std::invalid_argument);}
 }
 costs::Field overflow(0.);overflow.shape={std::numeric_limits<std::size_t>::max(),2};
 EXPECT_THROW(b::evaluate(p,overflow),std::invalid_argument);
}
TEST(Boundary, KnotContract) {
 Array s{0,1,2},d{0,1,0};
 EXPECT_DOUBLE_EQ(b::dref(s,d,-3),0);EXPECT_DOUBLE_EQ(b::dref(s,d,3),0);
 EXPECT_DOUBLE_EQ(b::dref(s,d,1),1);
 EXPECT_NEAR(b::dref(s,d,std::nextafter(1.,0.)),1,1e-12);
 EXPECT_NEAR(b::dref(s,d,std::nextafter(1.,2.)),1,1e-12);
 EXPECT_THROW(b::dref({0},{0},0),std::invalid_argument);
 EXPECT_THROW(b::dref({0,0},{0,1},0),std::invalid_argument);
 EXPECT_THROW(b::dref({1,0},{0,1},0),std::invalid_argument);
 EXPECT_THROW(b::dref({0,1},{0},0),std::invalid_argument);
}
