#include <ws/model/surface_path.hpp>

#include <ws/dmath/math.hpp>
#include <ws/model/surface_loop.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

using namespace ws::model;
using Catch::Approx;
using ws::dmath::Vec3;
using ws::testing::unwrap;

namespace {

constexpr double pi = std::numbers::pi;

Vec3 at(double colatitude, double longitude) {
    return Vec3{.x = ws::dmath::sin(colatitude) * ws::dmath::cos(longitude),
                .y = ws::dmath::sin(colatitude) * ws::dmath::sin(longitude),
                .z = ws::dmath::cos(colatitude)};
}

// Along the equator from longitude 0 to 0.3 in steps of 0.1, widening from 1 to 4.
SurfacePath equator() {
    std::vector<SurfacePath::Vertex> v;
    v.reserve(4);
    for (int i = 0; i < 4; ++i) {
        v.push_back({.direction = at(0.5 * pi, 0.1 * i), .width = 1.0 + i});
    }
    return unwrap(SurfacePath::create(std::move(v)));
}

} // namespace

TEST_CASE("surface paths refuse what no curve is", "[model][surface_path]") {
    const Vec3 a = at(0.5 * pi, 0.0);
    const Vec3 b = at(0.5 * pi, 0.1);
    CHECK_FALSE(SurfacePath::create({{.direction = a, .width = 1.0}}));
    CHECK_FALSE(SurfacePath::create(
        {{.direction = a, .width = 1.0}, {.direction = b * 2.0, .width = 1.0}}));
    CHECK_FALSE(
        SurfacePath::create({{.direction = a, .width = 1.0}, {.direction = b, .width = 0.0}}));
    CHECK_FALSE(
        SurfacePath::create({{.direction = a, .width = 1.0}, {.direction = a, .width = 1.0}}));
    CHECK_FALSE(SurfacePath::create(
        {{.direction = a, .width = 1.0}, {.direction = a * -1.0, .width = 1.0}}));
    // Crossing itself is fine: a path encloses nothing.
    CHECK(SurfacePath::create({{.direction = at(0.4 * pi, 0.0), .width = 1.0},
                               {.direction = at(0.6 * pi, 0.2), .width = 1.0},
                               {.direction = at(0.6 * pi, 0.0), .width = 1.0},
                               {.direction = at(0.4 * pi, 0.2), .width = 1.0}}));
}

TEST_CASE("surface paths measure angles and widths along their edges", "[model][surface_path]") {
    const SurfacePath path = equator();
    CHECK(path.edge_count() == 3);
    CHECK(path.max_width() == 4.0);

    // Above the middle of the second edge.
    const Vec3 q = at((0.5 * pi) - 0.02, 0.15);
    const SurfacePath::EdgePoint p = path.edge_point(1, q);
    CHECK(p.angle == Approx(0.02));
    CHECK(p.along == Approx(0.5));
    CHECK(path.width_at(1, p.along) == Approx(2.5));
    CHECK(path.angle_to(q) == Approx(0.02));

    // Past the end the nearest point is the last vertex, so the ends are round.
    const Vec3 beyond = at(0.5 * pi, 0.35);
    CHECK(path.edge_point(2, beyond).along == 1.0);
    CHECK(path.angle_to(beyond) == Approx(0.05));

    CHECK(path.edges_within(q, 0.021) == std::vector<std::uint32_t>{1});
    CHECK(path.edges_within(q, 0.06) == std::vector<std::uint32_t>{0, 1, 2});
    CHECK(path.edges_within(at(0.5 * pi, 0.05), 0.01) == std::vector<std::uint32_t>{0});
}

TEST_CASE("a surface path's cap holds all of it", "[model][surface_path]") {
    const SurfacePath path = equator();
    CHECK(path.cap_angle() < 0.5 * pi);
    for (const SurfacePath::Vertex& v : path.vertices()) {
        CHECK(angle_between(path.cap_centre(), v.direction) <= path.cap_angle() + 1e-12);
    }
}
