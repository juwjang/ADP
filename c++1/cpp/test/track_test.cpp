#include "track.hpp"
#include "mppi.hpp"
#include "numeric.hpp"
#include "vector_io.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <iomanip>
#include <iostream>

namespace {
using namespace mppi_racer;
using vectors::Json;
const double pi = std::acos(-1.0);

const Json& fixture(const char* name) {
    static const Json data = vectors::load(TRACK_FIXTURE);
    return data.at(name);
}

TrackGeometry make_track(const Json& case_data) {
    const auto& a = case_data.at("inputs");
    return TrackGeometry(a.at(0), a.at(1), a.at(2), a.at(3), a.at(4));
}

TEST(Track, ResampledTrackLengthAndSpacing) {
    auto g = make_track(fixture("circle"));
    const auto& tr = g.data();
    EXPECT_NEAR(tr.length, 2*pi*5, 2e-3*2*pi*5);
    EXPECT_NEAR(tr.spacing, .1, .001);
    EXPECT_EQ(tr.n, nearest_even(tr.length/tr.spacing));
}

TEST(Track, HeadingAndCurvatureOfCircle) {
    auto g = make_track(fixture("circle"));
    EXPECT_LT(std::abs(std::abs(g.data().psi[g.locate(0,5)])-pi), .03);
    for (double k : g.data().kappa) EXPECT_NEAR(k,.2,.01);
}

TEST(Track, LocateReturnsNearestIndex) {
    auto g = make_track(fixture("circle"));
    auto i = g.locate(5.3,.05);
    EXPECT_LT(std::hypot(g.data().x[i]-5,g.data().y[i]),.12);
}

TEST(Track, ProjectPointInsideCircleHasPositiveD) {
    auto g = make_track(fixture("circle"));
    auto hint = g.locate(5*std::cos(1.), 5*std::sin(1.));
    auto inside = g.project(4.5*std::cos(1.),4.5*std::sin(1.),hint);
    auto outside = g.project(5.3*std::cos(1.),5.3*std::sin(1.),hint);
    EXPECT_NEAR(inside.d,.5,.01);
    EXPECT_NEAR(outside.d,-.3,.01);
    EXPECT_NEAR(inside.s,5.,.03);
}

TEST(Track, ProjectFollowsHintForwardAcrossLapBoundary) {
    auto g = make_track(fixture("circle"));
    auto p = g.project(5*std::cos(.05),5*std::sin(.05),g.data().n-4);
    EXPECT_LT(p.idx,10);
    EXPECT_NEAR(p.s,.25,.03);
    EXPECT_LT(std::abs(p.d),.01);
}

TEST(Track, ProjectKeepsInputShape) {
    auto g = make_track(fixture("circle"));
    DenseArray<double,2> x({4,3}), y({4,3});
    DenseArray<int,2> hint({4,3});
    for (std::size_t i=0;i<4;++i)
        for (std::size_t j=0;j<3;++j) x.at({i,j}) = 5;
    auto p = g.project(x,y,hint);
    EXPECT_EQ(p.idx.shape(),x.shape());
    EXPECT_EQ(p.s.shape(),x.shape());
    EXPECT_EQ(p.d.shape(),x.shape());
    EXPECT_EQ(p.idx.at({3,2}),0);
}

TEST(Track, SpeedAndBoundsAreInterpolated) {
    auto g = make_track(fixture("variable"));
    EXPECT_EQ(g.data().vx[g.locate(0,5)],2);
    EXPECT_EQ(g.data().vx[g.locate(0,-5)],4);
    for (double v : g.data().d_left) EXPECT_EQ(v,1.2);
    for (double v : g.data().d_right) EXPECT_EQ(v,.8);
}

TEST(Track, SDiffWrapsToShortestSignedDistance) {
    auto g = make_track(fixture("circle"));
    auto l = g.data().length;
    EXPECT_TRUE(matches_reference(g.s_diff(.5,l-.5),1.));
    EXPECT_TRUE(matches_reference(g.s_diff(l-.5,.5),-1.));
    EXPECT_EQ(g.s_diff(l/2,0),-l/2);
    EXPECT_EQ(g.s_diff(-l/2,0),-l/2);
}

TEST(Track, SightDistanceStraightIsMaxAndCircleIsLimited) {
    auto narrow = sight_distance(make_track(fixture("narrow")).data());
    auto wide = sight_distance(make_track(fixture("wide")).data());
    auto range = std::minmax_element(narrow.begin(),narrow.end());
    EXPECT_GE(*range.first,7.);
    EXPECT_LE(*range.first,13.);
    EXPECT_LT(*range.second-*range.first,1.5);
    EXPECT_NEAR(*std::min_element(wide.begin(),wide.end()),15.,.6);
    for (auto name : {"nonuniform","narrow","wide"}) {
        const auto& f = fixture(name);
        const auto g = make_track(f);
        const Array expected = f.at("sight");
        auto actual = sight_distance(g.data());
        ASSERT_EQ(actual.size(),expected.size());
        for (std::size_t i=0; i<actual.size(); ++i) {
            ASSERT_EQ(nearest_even(actual[i]/g.data().spacing),
                      nearest_even(expected[i]/f.at("spacing").get<double>()));
            ASSERT_TRUE(matches_reference(actual[i],expected[i]));
        }
    }
}

class ProjectionEquivalence : public ::testing::TestWithParam<int> {};
TEST_P(ProjectionEquivalence, MatchesOriginalSearchAtLapBoundary) {
    const auto& f = fixture("projection");
    const auto& w = f.at("windows").at(GetParam());
    auto g = make_track(f);
    for (std::size_t i=0; i<1024; ++i) {
        auto p = g.project(f.at("x")[i],f.at("y")[i],f.at("hints")[i],w.at("back"),w.at("fwd"));
        ASSERT_EQ(p.idx,w.at("idx")[i]) << i;
        ASSERT_TRUE(matches_reference(p.s,w.at("s")[i])) << i;
        ASSERT_TRUE(matches_reference(p.d,w.at("d")[i])) << i;
        EXPECT_NEAR(p.s,w.at("s")[i].get<double>(),1e-13);
        EXPECT_NEAR(p.d,w.at("d")[i].get<double>(),1e-13);
    }
}
INSTANTIATE_TEST_SUITE_P(Windows,ProjectionEquivalence,::testing::Values(0,1));

TEST(TrackOracle, SplineAndResampledFields) {
    std::array<double,4> maximum{};
    for (auto name : {"circle","variable","nonuniform","narrow","wide"}) {
        SCOPED_TRACE(name);
        const auto& f = fixture(name);
        const auto& args = f.at("inputs");
        PeriodicSpline spline(args[0],args[1]);
        auto g = make_track(f);
        const auto& tr = g.data();
        ASSERT_EQ(tr.n,f.at("n"));
        ASSERT_TRUE(matches_reference(tr.length,f.at("length")));
        ASSERT_TRUE(matches_reference(tr.spacing,f.at("spacing")));
        for (const auto& field : std::initializer_list<std::pair<const char*,const Array*>>{
                {"x",&tr.x},{"y",&tr.y},{"s",&tr.s},{"psi",&tr.psi},{"cos_psi",&tr.cos_psi},
                {"sin_psi",&tr.sin_psi},{"vx",&tr.vx},{"d_left",&tr.d_left},{"d_right",&tr.d_right},
                {"kappa",&tr.kappa}}) {
            const auto& expected = f.at(field.first);
            ASSERT_EQ(field.second->size(),expected.size());
            for (std::size_t i=0; i<expected.size(); ++i) {
                const double value = (*field.second)[i], ref = expected[i];
                ASSERT_TRUE(matches_reference(value,ref)) << field.first << "[" << i << "] "
                                                         << std::setprecision(17) << value << " vs " << ref;
                if (field.second == &tr.kappa) maximum[3] = std::max(maximum[3],std::abs(value-ref));
            }
        }
        for (std::size_t i=0; i<f.at("queries").size(); ++i) {
            auto sample = spline.evaluate(f.at("queries")[i]);
            std::array<Point,3> orders{sample.position,sample.first,sample.second};
            for (int k=0;k<3;++k) for (int axis=0;axis<2;++axis) {
                double ref = f.at("derivatives")[k][i][axis];
                ASSERT_TRUE(matches_reference(orders[k][axis],ref)) << i << " order " << k;
                maximum[k] = std::max(maximum[k],std::abs(orders[k][axis]-ref));
            }
        }
        auto left = spline.evaluate(std::nextafter(tr.length,0.));
        auto start = spline.evaluate(0.);
        for (int axis=0; axis<2; ++axis) {
            EXPECT_TRUE(matches_reference(left.position[axis],start.position[axis]));
            EXPECT_TRUE(matches_reference(left.first[axis],start.first[axis]));
            EXPECT_TRUE(matches_reference(left.second[axis],start.second[axis]));
        }
    }
    std::cout << std::scientific << std::setprecision(9) << "max absolute errors (xy, d1, d2, kappa):";
    for (double error : maximum) std::cout << ' ' << error;
    std::cout << '\n';
}

TEST(TrackEdges, TiesAndCandidateEndpoints) {
    TrackGeometry two({0,1},{0,0},{1,1},{1,1},{1,1},1.);
    EXPECT_EQ(two.locate(.5,0),0);
    EXPECT_EQ(two.project(.5,0,0).idx,1);  // first offset -3 wraps to 1
    auto g = make_track(fixture("circle"));
    const auto& t = g.data();
    for (int offset : {-4,-3,12,13}) {
        const int i = 20+offset;
        EXPECT_EQ(g.project(t.x[i],t.y[i],20).idx,20+std::clamp(offset,-3,12));
    }
}

TEST(TrackEdges, RejectsDuplicatesAndInvalidSampling) {
    EXPECT_THROW(PeriodicSpline({0,1,1},{0,0,0}),std::invalid_argument);
    EXPECT_THROW(PeriodicSpline({0,1,0},{0,0,0}),std::invalid_argument);
    EXPECT_THROW(TrackGeometry({0,1},{0,0},{1},{1,1},{1,1}),std::invalid_argument);
    EXPECT_THROW(TrackGeometry({0,1},{0,0},{1,1},{1,1},{1,1},100.),std::invalid_argument);
}

TEST(TrackEdges, BroadcastAndEmptyQueries) {
    auto g = make_track(fixture("circle"));
    DenseArray<double,2> a({2,1}), b({1,3});
    a.at({1,0}) = 4.;
    b.at({0,2}) = 2.;
    auto distances = g.s_diff(a,b);
    EXPECT_EQ(distances.shape(),(std::array<std::size_t,2>{2,3}));
    EXPECT_EQ(distances.at({1,2}),g.s_diff(4.,2.));
    DenseArray<int,2> hint({1,3});
    auto projections = g.project(a,b,hint);
    EXPECT_EQ(projections.idx.shape(),distances.shape());
    EXPECT_EQ(projections.idx.at({1,2}),g.project(4.,2.,0).idx);
    DenseArray<double,2> empty({0,3});
    EXPECT_EQ(g.project(empty,b,hint).s.shape(),empty.shape());
    EXPECT_THROW(g.project(empty,a,hint),std::invalid_argument);
}

TEST(TrackEdges, SegmentIntersectionBoundaries) {
    Point p{0,0}, q{1,0};
    EXPECT_EQ(segments_cross(p,q, std::vector<Point>{{1,0},{2,0}},
                             std::vector<Point>{{1,1},{2,1}}), (std::vector<bool>{true,false}));
    EXPECT_TRUE(segments_cross(p,q,{1,0},{1,1}));
    EXPECT_TRUE(segments_cross(p,q,{.5,1},{.5,-1}));
    EXPECT_FALSE(segments_cross(p,q,{0,0},{1,0}));
    EXPECT_FALSE(segments_cross(p,q,{2,-1},{2,1}));
    EXPECT_FALSE(segments_cross(p,q,{.5,0},{.5,1e-12}));
    EXPECT_TRUE(segments_cross(p,q,{.5,0},{.5,std::nextafter(1e-12,1.)}));
}

TEST(Track, RuleProfileCapsCurvatureAndTopSpeed) {
    // 반지름 5 m 원(곡률 약 0.2): 횡가속 한도 7이면 sqrt(7/0.2) = 5.92 m/s, 최고 속도가 더 낮으면 그 값으로 묶인다.
    auto g = make_track(fixture("circle"));
    MPPI m(g, MPPIParams{}, 0);
    m.apply_speed_profile(g.prepare_rule_profile(7., 5., 7., 7.4));
    for (double v : g.data().vx) EXPECT_NEAR(v, std::sqrt(7./.2), .16);
    m.apply_speed_profile(g.prepare_rule_profile(7., 5., 7., 5.));
    for (double v : g.data().vx) EXPECT_DOUBLE_EQ(v, 5.);
    EXPECT_THROW(g.prepare_rule_profile(0., 5., 7., 7.4), std::invalid_argument);
    EXPECT_THROW(g.prepare_rule_profile(7., NAN, 7., 7.4), std::invalid_argument);
    EXPECT_THROW(g.prepare_rule_profile(7., 5., -1., 7.4), std::invalid_argument);
    EXPECT_THROW(g.prepare_rule_profile(7., 5., 7., INFINITY), std::invalid_argument);
}

TEST(Track, RuleProfilePropagatesAccelerationAndBraking) {
    // 긴 타원(장반경 8 m, 단반경 3 m): 끝의 급커브(곡률 0.89) 앞은 감속 한도, 뒤는 가속 한도, 긴 변은 최고 속도로 이어진다.
    Array x, y;
    for (int i = 0; i < 80; ++i) {
        const double a = 2*pi*i/80;
        x.push_back(8*std::cos(a));
        y.push_back(3*std::sin(a));
    }
    TrackGeometry g(x, y, Array(80, 1.), Array(80, 1.), Array(80, 1.));
    MPPI m(g, MPPIParams{}, 0);
    const double a_lat = 7., a_acc = 5., a_dec = 7., v_top = 7.4;
    m.apply_speed_profile(g.prepare_rule_profile(a_lat, a_acc, a_dec, v_top));
    const auto& tr = g.data();
    const std::size_t n = tr.vx.size();
    const double up = 2*a_acc*tr.spacing, down = 2*a_dec*tr.spacing, tol = 1e-9;
    int at_top = 0, rising = 0, braking = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const std::size_t next = (i+1)%n, prev = (i+n-1)%n;
        const double v = tr.vx[i];
        const double cap = std::min(v_top, std::sqrt(a_lat/std::max(std::abs(tr.kappa[i]), 1e-4)));
        EXPECT_LE(v, cap + tol) << i;
        EXPECT_LE(tr.vx[next]*tr.vx[next], v*v + up + tol) << i;    // 가속 한도
        EXPECT_LE(v*v, tr.vx[next]*tr.vx[next] + down + tol) << i;  // 감속 한도
        // 가장 빠른 프로파일: 점마다 상한, 가속 한도, 감속 한도 중 하나에 닿아 있다.
        const bool on_cap = v > cap - tol;
        const bool on_acc = v*v > tr.vx[prev]*tr.vx[prev] + up - tol;
        const bool on_dec = v*v > tr.vx[next]*tr.vx[next] + down - tol;
        EXPECT_TRUE(on_cap || on_acc || on_dec) << i;
        at_top += v > v_top - tol;
        rising += on_acc && !on_cap;
        braking += on_dec && !on_cap;
    }
    EXPECT_GT(at_top, 0);
    EXPECT_GT(rising, 0);
    EXPECT_GT(braking, 0);
}

TEST(Track, RuleProfileHonorsPointCaps) {
    // 점별 상한: 반지름 5 m 원(규칙 속도 약 5.92)에서 한 점만 2 m/s로 묶으면 그 점은 2, 앞으로는 가속 한도,
    // 뒤로는 감속 한도로 이어지고 반대편은 그대로다. 모두 무한대인 상한은 상한이 없는 것과 같다.
    auto g = make_track(fixture("circle"));
    MPPI m(g, MPPIParams{}, 0);
    const auto& tr = g.data();
    const std::size_t n = tr.vx.size(), at = n/2;
    m.apply_speed_profile(g.prepare_rule_profile(7., 5., 7., 7.4));
    const Array free = tr.vx;
    m.apply_speed_profile(g.prepare_rule_profile(7., 5., 7., 7.4, Array(n, INFINITY)));
    EXPECT_EQ(tr.vx, free);
    Array cap(n, INFINITY);
    cap[at] = 2.;
    m.apply_speed_profile(g.prepare_rule_profile(7., 5., 7., 7.4, cap));
    EXPECT_DOUBLE_EQ(tr.vx[at], 2.);
    const double up = 2*5.*tr.spacing, down = 2*7.*tr.spacing;
    double ahead = 2., behind = 2.;
    for (std::size_t k = 1; k <= 3; ++k) {
        ahead = std::sqrt(ahead*ahead + up);
        behind = std::sqrt(behind*behind + down);
        EXPECT_NEAR(tr.vx[at+k], ahead, 1e-9) << k;
        EXPECT_NEAR(tr.vx[at-k], behind, 1e-9) << k;
    }
    EXPECT_NEAR(tr.vx[(at+n/2)%n], free[(at+n/2)%n], 1e-9);
    EXPECT_THROW(g.prepare_rule_profile(7., 5., 7., 7.4, Array(n-1, 1.)), std::invalid_argument);
    cap[at] = NAN;
    EXPECT_THROW(g.prepare_rule_profile(7., 5., 7., 7.4, cap), std::invalid_argument);
    cap[at] = -1.;
    EXPECT_THROW(g.prepare_rule_profile(7., 5., 7., 7.4, cap), std::invalid_argument);
}

TEST(Track, ResampleSpeedMatchesTheWaypointProfile) {
    // resample_speed는 prepare_speed_profile이 적용할 값을 돌려주기만 하고 트랙에는 적용하지 않는다.
    const Array x{0.,10.,10.,0.}, y{0.,0.,8.,8.}, widths(4, 2.), v{1.,2.,3.,4.};
    TrackGeometry g(x, y, Array(4, 2.), widths, widths);
    MPPI m(g, MPPIParams{}, 0);
    const Array resampled = g.resample_speed(v);
    ASSERT_EQ(resampled.size(), g.data().vx.size());
    EXPECT_NE(g.data().vx, resampled);
    m.apply_speed_profile(g.prepare_speed_profile(v));
    EXPECT_EQ(g.data().vx, resampled);
    EXPECT_THROW(g.resample_speed(Array(3, 1.)), std::invalid_argument);
    EXPECT_THROW(g.resample_speed(Array{1., NAN, 3., 4.}), std::invalid_argument);
}
}  // namespace
