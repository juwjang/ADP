#include "injection.hpp"
#include "numeric.hpp"
#include "vector_io.hpp"
#include <Eigen/Core>
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

namespace mr = mppi_racer;
using vectors::Json;
using vectors::require_shape;
static_assert(__cplusplus == 201703L);

TEST(Numeric, PythonModulo) {
    EXPECT_EQ(mr::modulo(-3, 4), 1);
    EXPECT_EQ(mr::modulo(3, -4), -1);
    EXPECT_EQ(mr::modulo(std::numeric_limits<int>::min(), -1), 0);
    EXPECT_EQ(mr::modulo(-4.5, 2.0), 1.5);
    EXPECT_EQ(mr::modulo(4.5, -2.0), -1.5);
    EXPECT_TRUE(std::signbit(mr::modulo(4.0, -2.0)));
    EXPECT_THROW(mr::modulo(1, 0), std::domain_error);
    EXPECT_THROW(mr::modulo(1.0, 0.0), std::domain_error);
}

TEST(Numeric, NearestEven) {
    for (double sign : {-1.0, 1.0}) {
        EXPECT_EQ(mr::nearest_even(sign * 2.5), sign * 2.0);
        EXPECT_EQ(mr::nearest_even(sign * 3.5), sign * 4.0);
        EXPECT_EQ(mr::nearest_even(sign * std::nextafter(0.5, 1.0)), sign);
        EXPECT_EQ(mr::nearest_even(sign * std::nextafter(0.5, 0.0)), 0.0);
    }
    EXPECT_TRUE(std::signbit(mr::nearest_even(-0.5)));
}

TEST(Numeric, ReferenceTolerance) {
    EXPECT_TRUE(mr::matches_reference(1e-12, 0));
    EXPECT_FALSE(mr::matches_reference(std::nextafter(1e-12, 1.0), 0));
    EXPECT_TRUE(mr::matches_reference(1e6 + 0.0009, 1e6));
    EXPECT_FALSE(mr::matches_reference(1e6 + 0.0011, 1e6));
}

TEST(Arrays, COrderAndEmptyAxes) {
    mr::Noise n({2, 3, 2});
    n.at({1, 1, 0}) = 5.0;
    Eigen::Map<const Eigen::Matrix<double, 6, 2, Eigen::RowMajor>> rows(n.data());
    EXPECT_EQ(rows(4, 0), 5.0);
    EXPECT_THROW(n.at({0, 3, 0}), std::out_of_range);
    mr::Noise empty({2, 0, 6});
    EXPECT_EQ(empty.shape(), (mr::Noise::Shape{2, 0, 6}));
    EXPECT_THROW(empty.at({0, 0, 0}), std::out_of_range);
    EXPECT_THROW(mr::Noise({std::numeric_limits<std::size_t>::max(), 2, 1}), std::length_error);
}

TEST(Injection, FixedNoiseAndClock) {
    const mr::Clock clock = [] { return 0.025; };
    mr::Noise fixed({1, 2, 2});
    fixed.at({0, 1, 1}) = -0.4;
    const mr::NoiseSource replay = [&](const mr::NoiseRequest& req) {
        EXPECT_EQ(fixed.shape(), (mr::Noise::Shape{req.samples, req.horizon, 2}));
        return fixed;
    };
    EXPECT_EQ(replay({1, 2, 1.0, {}, {}}).at({0, 1, 1}), -0.4);
    EXPECT_EQ(clock(), 0.025);
}

TEST(VectorIO, NonfiniteAndExactTypes) {
    EXPECT_TRUE(std::isnan(vectors::number("nan")));
    EXPECT_EQ(vectors::number("inf"), std::numeric_limits<double>::infinity());
    EXPECT_EQ(vectors::number("-inf"), -std::numeric_limits<double>::infinity());
    EXPECT_THROW(vectors::number(nullptr), std::invalid_argument);
    EXPECT_NO_THROW(vectors::compare(Json({NAN, INFINITY, -INFINITY}), Json({"nan", "inf", "-inf"})));
    EXPECT_THROW(vectors::compare("inf", "-inf"), std::runtime_error);
    EXPECT_THROW(vectors::compare("nan", 0.0), std::runtime_error);
    EXPECT_THROW(vectors::compare(false, 0), std::runtime_error);
    EXPECT_THROW(vectors::compare(3.0, 3), std::runtime_error);
    EXPECT_THROW(vectors::compare(10000000001LL, 10000000000LL), std::runtime_error);
    EXPECT_THROW(require_shape(Json::parse("[[1],[2,3]]"), {2,1}), std::invalid_argument);
    EXPECT_THROW(vectors::compare(Json::parse("[[1]]"), Json::parse("[1]")), std::runtime_error);
}

static Json fixture(const char* name) {
    return vectors::load(std::filesystem::path(VECTOR_DIR) / name);
}

static void check_single(const char* name, std::size_t obstacles) {
    auto j = fixture(name);
    require_shape(j.at("input").at("obstacles"), {obstacles, 6});
    for (auto key : {"noise", "candidates"}) require_shape(j.at(key), {64,30,2});
    for (auto key : {"projection_indices","ttc","stage_costs"}) require_shape(j.at(key), {64,30});
    for (const auto& term : j.at("cost_components")) require_shape(term, {64,30});
    for (auto key : {"weights","smoothness","total_costs"}) require_shape(j.at(key), {64});
    require_shape(j.at("mean_controls"), {30,2});
    require_shape(j.at("trajectory"), {31,4});
    EXPECT_EQ(j.at("shield").at("active"), obstacles != 0);
    for (const auto& row : j.at("projection_indices"))
        for (const auto& index : row) ASSERT_TRUE(index.is_number_integer());
    for (std::size_t k = 0; k < 64; ++k) {
        double total = vectors::number(j.at("smoothness")[k]);
        for (const auto& stage : j.at("stage_costs")[k]) total += vectors::number(stage);
        vectors::compare(total, j.at("total_costs")[k], "total_costs/" + std::to_string(k));
    }
}

TEST(Vectors, Clear) { check_single("clear.json", 0); }
TEST(Vectors, Obstacle) { check_single("obstacle.json", 1); }

TEST(Vectors, Continuous) {
    const auto j = fixture("continuous.json");
    require_shape(j.at("rng_normal"), {64});
    require_shape(j.at("noise"), {30,1024,30,2});
    ASSERT_EQ(j.at("steps").size(), 30u);
    for (const auto& step : j.at("steps")) {
        require_shape(step.at("state"), {4});
        require_shape(step.at("obstacles"), {step.at("obstacles").size(), 6});
        require_shape(step.at("trajectory"), {31,4});
        require_shape(step.at("mean_controls"), {30,2});
        require_shape(step.at("prev_u"), {2});
        require_shape(step.at("next_prev_u"), {2});
        EXPECT_TRUE(step.at("shield").is_boolean());
    }
}

TEST(Vectors, Boundaries) {
    const auto j = fixture("boundaries.json");
    ASSERT_EQ(j.at("shield_cases").size(), 3u);
    for (const auto& item : j.at("shield_cases"))
        vectors::compare(item.at("ttc") < j.at("shield_floor"), item.at("active"));
    EXPECT_EQ(j.at("escape_history").size(), 82u);
    vectors::compare(j.at("reset_after_shield_off").at("active"), false);
}
