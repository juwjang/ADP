#include "cond_decel.hpp"
#include "raw_confirm.hpp"
#include "stuck_release.hpp"
#include <gtest/gtest.h>
#include <cmath>
using namespace mppi_racer;
TEST(Modules, DecelerationExactBoundaries) {
 Track t{};t.length=40;t.spacing=.1;t.n=400;t.d_left=Array(400,1);t.d_right=t.d_left;
 auto cap=[&](std::vector<Obstacle> o,double s=0){return b::cond_decel_cap(t,s,0,o,.25,.25,2.5,.75,1.5,.75);};
 EXPECT_TRUE(std::isinf(cap({})));
 EXPECT_TRUE(std::isinf(cap({{.25,.5,-.2,.2,0,0}})));
 EXPECT_TRUE(std::isinf(cap({{-1,-.5,-.2,.2,0,0}})));
 EXPECT_TRUE(std::isinf(cap({{2,2.3,1.,1.25,0,0}})));
 EXPECT_NEAR(cap({{1.,1.25,-.2,.2,0,0}}),1.5,1e-12);
 EXPECT_NEAR(cap({{2,2.3,-.2,.2,0,0},{1.,1.25,-.2,.2,0,0}}),1.5,1e-12);
 EXPECT_NEAR(cap({{.5,.75,-.2,.2,0,0}},39.5),1.5,1e-12);
}
TEST(Modules, RawFirstFrameAndPassedBoundary) {
 Track t{};t.length=40;t.spacing=.1;t.n=400;t.d_left=Array(400,1);t.d_right=t.d_left;
 b::RawConfig c;c.confirm_frames=1;b::RawConfirmer raw(t,c);
 raw.update(0,{{1,1.25,-.125,.125}});EXPECT_TRUE(raw.confirmed().empty());
 raw.update(.025,{{1,1.25,-.125,.125}});ASSERT_EQ(raw.confirmed().size(),1);
 raw.update(.05,{},3.25);EXPECT_EQ(raw.confirmed().size(),1);
 raw.update(.075,{},3.25+1e-12);EXPECT_TRUE(raw.confirmed().empty());
}
TEST(Modules, EscapeConfigAndReset) {
 b::EscapeConfig c;c.ttc_min=.5;
 EXPECT_THROW((b::ShieldStuckRelease(c,.155,.29,.25,.33,1.5,.5)),std::invalid_argument);
 b::ShieldStuckRelease release({},.155,.29,.25,.33,1.5,.5);
 release.observe(.07);release.reset();ASSERT_TRUE(release.state().last_speed);
 EXPECT_DOUBLE_EQ(*release.state().last_speed,.07);
 EXPECT_FALSE(release.state().active);
}
