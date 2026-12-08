#include "mppi.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <limits>

using namespace mppi_racer;
using namespace mppi_racer::costs;

namespace {
TrackGeometry track() {
    return TrackGeometry({0.,10.,10.,0.},{0.,0.,10.,10.},
                         Array(4,3.),Array(4,1.),Array(4,1.));
}
bool bits_equal(const Array& a,const Array& b) {
    return a.size()==b.size() && (a.empty() || std::memcmp(a.data(),b.data(),a.size()*sizeof(double))==0);
}
TEST(Footprint, DisabledStageUsesLegacyCostsBitForBit) {
    auto tr=track(); MPPIParams p; p.horizon=1; p.wall_hit_w=100.;
    EXPECT_EQ(p.footprint,0);
    MPPI m(tr,p);
    ModelBatch traj({1,2,4});
    const int i=8; const auto& td=tr.data();
    for (std::size_t t=0;t<2;++t) {
        traj.at({0,t,0})=td.x[i]; traj.at({0,t,1})=td.y[i];
        traj.at({0,t,2})=td.psi[i]+.3; traj.at({0,t,3})=2.;
    }
    DenseArray<double,2> steer({1,1});
    const auto fr=m.frenet(traj,i);
    const std::vector<Obstacle> obs{{fr.s.values[0]+.7,fr.s.values[0]+1.,.2,.5,.1,.03}};
    StageTrace trace;
    auto result=m.stage_costs(traj,steer,i,obs,&trace);
    Field l(Shape{1,1}),r(Shape{1,1});
    const auto idx=fr.idx.at({0,0});
    l.values[0]=td.d_left[idx]; r.values[0]=td.d_right[idx];
    auto bc=bounds_cost(fr.d,l,r,p.half_width,p.bounds_margin,p.w_bounds);
    auto wc=wall_hit_cost(fr.d,l,r,p.half_width,p.bounds_margin,p.wall_hit_w);
    auto gaps=obstacle_gaps(fr.s,fr.d,Field(Shape{1},Array{p.dt}),obs,tr,p.half_width,p.half_length);
    auto oc=obstacle_cost(gaps.ahead,gaps.behind,gaps.gap_d,p.obs_margin_s,p.obs_margin_d,p.w_collision,p.w_near,p.obs_inflate);
    Field v(Shape{1,1},Array{2.});
    auto ttc=time_to_collision(gaps.ahead,gaps.gap_d,v,Field(Shape{1},Array{.1}),&gaps.behind);
    EXPECT_TRUE(bits_equal(trace.terms.at("bounds_cost").values,bc.values));
    EXPECT_TRUE(bits_equal(trace.terms.at("wall_hit_cost").values,wc.values));
    EXPECT_TRUE(bits_equal(trace.terms.at("obstacle_cost").values,oc.values));
    EXPECT_TRUE(bits_equal(result.ttc.values,ttc.values));
}
TEST(Footprint, AlignedAndTurnedWalls) {
    Field h(Shape{2},Array{0.,.3});
    const auto e=footprint_extents(h,.435,.105,.1016,.03);
    EXPECT_DOUBLE_EQ(e.d_max.values[0],.1016+.03);
    EXPECT_DOUBLE_EQ(e.d_min.values[0],-(.1016+.03));
    EXPECT_NEAR(e.d_max.values[1],(.435+.03)*std::sin(.3)+(.1016+.03)*std::cos(.3),1e-15);
    Field d(Shape{2},Array{.75,.75}),left(1.),right(1.);
    auto cost=footprint_bounds_cost(d,left,right,e,.1,500.,false);
    EXPECT_GT(cost.values[1],cost.values[0]);
    auto hit=footprint_bounds_cost(d,left,right,e,.1,500.,true);
    EXPECT_GT(hit.values[1],hit.values[0]);
}
TEST(Footprint, RotatedMovingObstacleAndEmpty) {
    auto tr=track();
    Field s(Shape{1,1},Array{2.}),d(Shape{1,1},Array{.1}),time(Shape{1},Array{.5}),heading(Shape{1,1},Array{.3});
    auto e=footprint_extents(heading,.435,.105,.1016,.03);
    std::vector<Obstacle> obs{{3.,3.5,.5,.8,.2,.1}};
    auto gaps=footprint_obstacle_gaps(s,d,time,obs,tr,e);
    const double c=std::cos(.3), sn=std::sin(.3);
    const double smax=.465*c+.1316*sn, smin=.075*c-.1316*sn;
    const double dmax=.465*sn+.1316*c;
    EXPECT_NEAR(gaps.ahead.values[0],1.1-smax,1e-12);
    EXPECT_NEAR(gaps.behind.values[0],-1.6+smin,1e-12);
    EXPECT_NEAR(gaps.gap_d.values[0],.55-(.1+dmax),1e-12);
    auto empty=footprint_obstacle_gaps(s,d,time,{},tr,e);
    EXPECT_EQ(empty.ahead.shape,(Shape{1,1,0}));
    EXPECT_TRUE(empty.ahead.values.empty());
    EXPECT_TRUE(empty.behind.values.empty());
    EXPECT_TRUE(empty.gap_d.values.empty());
}
TEST(Footprint, RejectsInvalidParameters) {
    auto tr=track(); MPPIParams p;
    p.fp_front=p.fp_rear; EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p=MPPIParams{}; p.fp_margin=-.01; EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p=MPPIParams{}; p.fp_half_width=std::numeric_limits<double>::infinity(); EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p=MPPIParams{}; p.footprint=3; EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
}
TEST(Footprint, ExtentOnlyRejectsANegativeWidth) {
    auto tr=track(); MPPIParams p; p.grp_extent_only=-.01;
    EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p.grp_extent_only=.25; EXPECT_NO_THROW(MPPI(tr,p));
}
TEST(Footprint, UnderSlopeRejectsBadValues) {
    auto tr=track(); MPPIParams p; p.under_slope=-.1; EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p=MPPIParams{}; p.under_look=0.; EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p=MPPIParams{}; p.under_slope=.45; EXPECT_NO_THROW(MPPI(tr,p));
}
TEST(Footprint, ExtentMemRejectsANegativeCount) {
    auto tr=track(); MPPIParams p; p.grp_extent_mem=-1;
    EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p.grp_extent_mem=40; EXPECT_NO_THROW(MPPI(tr,p));
}
TEST(Footprint, SliverMppiRejectsANegativeWidth) {
    auto tr=track(); MPPIParams p; p.grp_sliver_mppi=-.01;
    EXPECT_THROW(MPPI(tr,p),std::invalid_argument);
    p.grp_sliver_mppi=.25; EXPECT_NO_THROW(MPPI(tr,p));
}
TEST(Footprint, WallCornerSeesTheFrontCorner) {
    auto cost=[](const TrackGeometry& tr,int corner,double yaw,double offset) {
        MPPIParams p; p.horizon=1; p.wall_corner=corner;
        MPPI m(tr,p);
        ModelBatch traj({1,2,4});
        const int i=8; const auto& td=tr.data();
        for (std::size_t t=0;t<2;++t) {
            traj.at({0,t,0})=td.x[i]-offset*std::sin(td.psi[i]); traj.at({0,t,1})=td.y[i]+offset*std::cos(td.psi[i]);
            traj.at({0,t,2})=td.psi[i]+yaw; traj.at({0,t,3})=2.;
        }
        DenseArray<double,2> steer({1,1});
        StageTrace trace;
        m.stage_costs(traj,steer,i,{},&trace);
        return trace.terms.at("bounds_cost").values[0];
    };
    // 폭이 일정한 좁은 트랙: 벽과 나란하면 중심 기준과 같다
    TrackGeometry flat({0.,10.,10.,0.},{0.,0.,10.,10.},Array(4,3.),Array(4,.3),Array(4,.3));
    EXPECT_NEAR(cost(flat,1,0.,0.),cost(flat,0,0.,0.),1e-12);
    // 벽 쪽으로 틀면 중심 기준은 0인데, 앞 왼쪽 모서리가 여유 구간(벽에서 0.10 m)에 들어가 비용이 생긴다
    EXPECT_EQ(cost(flat,0,.3,0.),0.);
    const double reach=.29*std::sin(.3)+.155*std::cos(.3);
    EXPECT_NEAR(cost(flat,1,.3,0.),500.*std::pow(reach-(.3-.1),2),1e-6);
    // 앞에서 왼쪽 벽이 좁아지는 트랙: 나란히 달려도 앞 모서리가 만나는 벽이 더 가까워 비용이 커진다
    TrackGeometry narrowing({0.,10.,10.,0.},{0.,0.,10.,10.},Array(4,3.),Array{.5,.2,.5,.5},Array(4,.5));
    EXPECT_GT(cost(narrowing,1,0.,.25),cost(narrowing,0,0.,.25));
    EXPECT_GT(cost(narrowing,0,0.,.25),0.);
}
}
