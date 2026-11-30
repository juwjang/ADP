#include "track.hpp"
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
}  // namespace
