#include <ws/model/surface_loop.hpp>

#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <numbers>
#include <vector>

using namespace ws::model;
using ws::dmath::Vec3;
using ws::testing::unwrap;

namespace {

constexpr double pi = std::numbers::pi;

Vec3 at(double colatitude, double longitude) {
    return Vec3{.x = ws::dmath::sin(colatitude) * ws::dmath::cos(longitude),
                .y = ws::dmath::sin(colatitude) * ws::dmath::sin(longitude),
                .z = ws::dmath::cos(colatitude)};
}

// A regular polygon about the north pole, counter-clockwise seen from outside.
SurfaceLoop ring(double colatitude, int sides, double width = 1.0) {
    std::vector<SurfaceLoop::Vertex> v;
    v.reserve(static_cast<std::size_t>(sides));
    for (int i = 0; i < sides; ++i) {
        v.push_back({.direction = at(colatitude, 2.0 * pi * i / sides), .width = width});
    }
    return unwrap(SurfaceLoop::create(std::move(v)));
}

SurfaceLoop reversed(const SurfaceLoop& loop) {
    std::vector<SurfaceLoop::Vertex> v(loop.vertices().rbegin(), loop.vertices().rend());
    return unwrap(SurfaceLoop::create(std::move(v)));
}

// A chevron about the north pole with a notch cut into it at longitude 0, so the vertex at the
// notch's tip is reflex.
SurfaceLoop chevron() {
    return unwrap(SurfaceLoop::create({
        {.direction = at(0.05, 0.0), .width = 1.0},
        {.direction = at(0.3, 0.5), .width = 1.0},
        {.direction = at(0.3, 2.0), .width = 1.0},
        {.direction = at(0.3, 4.0), .width = 1.0},
        {.direction = at(0.3, -0.5), .width = 1.0},
    }));
}

// Whether `p` lies on the minor arc from a to b, given it lies on that arc's great circle.
bool on_arc(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 n = ws::dmath::cross(a, b);
    return ws::dmath::dot(ws::dmath::cross(a, p), n) >= 0.0 &&
           ws::dmath::dot(ws::dmath::cross(p, b), n) >= 0.0;
}

// Inside by counting crossings of the arc from `q` to `outside` with the loop's edges.
bool inside_by_crossings(const SurfaceLoop& loop, const Vec3& q, const Vec3& outside) {
    const auto v = loop.vertices();
    const Vec3 path = ws::dmath::cross(q, outside);
    int crossings = 0;
    for (std::size_t i = 0; i < v.size(); ++i) {
        const Vec3& a = v[i].direction;
        const Vec3& b = v[(i + 1) % v.size()].direction;
        // The great circles meet at a point and its opposite; the arcs cross if either lies on
        // both.
        const Vec3 meet = ws::dmath::normalized(ws::dmath::cross(path, ws::dmath::cross(a, b)));
        for (const Vec3& p : {meet, -meet}) {
            if (on_arc(p, a, b) && on_arc(p, q, outside)) {
                ++crossings;
            }
        }
    }
    return crossings % 2 == 1;
}

} // namespace

TEST_CASE("surface loops refuse geometry they cannot hold", "[model][surface_loop]") {
    const Vec3 x{.x = 1.0};
    const Vec3 y{.y = 1.0};
    const Vec3 z{.z = 1.0};
    CHECK_FALSE(SurfaceLoop::create({{.direction = x}, {.direction = y}}));
    CHECK_FALSE(SurfaceLoop::create({{.direction = x}, {.direction = y}, {.direction = x * 2.0}}));
    CHECK_FALSE(SurfaceLoop::create({{.direction = x}, {.direction = x}, {.direction = z}}));
    CHECK_FALSE(SurfaceLoop::create({{.direction = x}, {.direction = -x}, {.direction = z}}));
    CHECK_FALSE(
        SurfaceLoop::create({{.direction = x}, {.direction = y, .width = 0.0}, {.direction = z}}));
    CHECK(SurfaceLoop::create({{.direction = x}, {.direction = y}, {.direction = z}}));
}

TEST_CASE("surface loops measure the region on their left", "[model][surface_loop]") {
    // The octant triangle covers an eighth of the sphere.
    const SurfaceLoop octant = unwrap(SurfaceLoop::create(
        {{.direction = {.x = 1.0}}, {.direction = {.y = 1.0}}, {.direction = {.z = 1.0}}}));
    CHECK(octant.enclosed_area() == Catch::Approx(pi / 2.0).epsilon(1e-12));

    // A fine polygon approaches the cap it is inscribed in.
    const SurfaceLoop cap = ring(0.2, 720);
    CHECK(cap.enclosed_area() == Catch::Approx(2.0 * pi * (1.0 - std::cos(0.2))).epsilon(1e-4));
    CHECK(reversed(cap).enclosed_area() ==
          Catch::Approx((4.0 * pi) - cap.enclosed_area()).epsilon(1e-12));

    CHECK(cap.cap_centre().z == Catch::Approx(1.0));
    CHECK(cap.cap_angle() == Catch::Approx(0.2));
    // Clockwise, the loop encloses all but the cap, which no smaller cap holds.
    CHECK(reversed(cap).cap_angle() == pi);
}

TEST_CASE("surface loops find their nearest point and side", "[model][surface_loop]") {
    const SurfaceLoop cap = ring(0.2, 720, 3.0);
    const auto pole = cap.nearest(Vec3{.z = 1.0});
    CHECK(pole.signed_angle == Catch::Approx(-0.2).epsilon(1e-4));
    CHECK(pole.width == Catch::Approx(3.0));
    CHECK(cap.nearest(at(0.5, 1.0)).signed_angle == Catch::Approx(0.3).epsilon(1e-4));
    CHECK(cap.nearest(at(0.15, 2.0)).signed_angle == Catch::Approx(-0.05).epsilon(1e-3));
    CHECK(reversed(cap).nearest(Vec3{.z = 1.0}).signed_angle > 0.0);

    // Width runs linearly along an edge.
    const SurfaceLoop tapered =
        unwrap(SurfaceLoop::create({{.direction = at(0.3, 0.0), .width = 1.0},
                                    {.direction = at(0.3, 2.0), .width = 3.0},
                                    {.direction = at(0.3, 4.0), .width = 3.0}}));
    const Vec3 middle = ws::dmath::normalized(at(0.3, 0.0) + at(0.3, 2.0));
    CHECK(tapered.nearest(middle).width == Catch::Approx(2.0));
}

TEST_CASE("surface loop sides agree with counting crossings", "[model][surface_loop]") {
    ws::dmath::Rng rng{42};
    for (const SurfaceLoop& loop : {ring(0.4, 9), chevron(), reversed(chevron())}) {
        // Opposite the loop, which lies near the north pole: inside only for a clockwise loop.
        const Vec3 outside = -loop.cap_centre();
        const bool outside_is_inside = loop.enclosed_area() >= 2.0 * pi;
        for (int i = 0; i < 2000; ++i) {
            // Points near the loop, where the side is hardest to get right.
            const Vec3 q = at(rng.uniform(0.0, 0.6), rng.uniform(-pi, pi));
            const bool inside = loop.nearest(q).signed_angle < 0.0;
            REQUIRE(inside == (inside_by_crossings(loop, q, outside) != outside_is_inside));
        }
    }
}

TEST_CASE("nearest among listed edges matches every edge when the nearest is listed",
          "[model][surface_loop]") {
    const SurfaceLoop loop = chevron();
    ws::dmath::Rng rng{7};
    for (int i = 0; i < 500; ++i) {
        const Vec3 q = at(rng.uniform(0.0, 0.6), rng.uniform(-pi, pi));
        const auto all = loop.nearest(q);
        const auto listed = loop.edges_within(q, std::abs(all.signed_angle));
        REQUIRE_FALSE(listed.empty());
        const auto some = loop.nearest(q, listed);
        REQUIRE(some.signed_angle == all.signed_angle);
        REQUIRE(some.width == all.width);
    }
}

TEST_CASE("surface loops that cross or fold back on themselves are refused", "[model][loop]") {
    const auto at = [](double x, double y) {
        return SurfaceLoop::Vertex{
            .direction = ws::dmath::normalized(Vec3{.x = x, .y = y, .z = 1.0}), .width = 1.0};
    };
    // A figure eight: its two lobes turn opposite ways.
    const auto eight = SurfaceLoop::create(
        {at(0, 0), at(0.1, 0.1), at(0.1, -0.1), at(0, 0.001), at(-0.1, 0.1), at(-0.1, -0.1)});
    REQUIRE_FALSE(eight);
    CHECK(eight.error().code == ws::ErrorCode::InvalidArgument);
    // A bow tie crossing in the middle of two arcs.
    CHECK_FALSE(SurfaceLoop::create({at(0, 0), at(0.1, 0.1), at(0.1, 0), at(0, 0.1)}));
    // A spike running straight back the way it came.
    CHECK_FALSE(SurfaceLoop::create({at(0, 0), at(0.1, 0), at(0.2, 0), at(0.1, 0), at(0.1, 0.1)}));
    // Two arcs touching at a vertex of a third.
    CHECK_FALSE(
        SurfaceLoop::create({at(0, 0), at(0.2, 0), at(0.1, 0.1), at(0.1, 0), at(0.05, 0.2)}));

    // A comb with many teeth is simple however close they come.
    std::vector<SurfaceLoop::Vertex> comb;
    for (int i = 0; i < 40; ++i) {
        comb.push_back(at(0.01 * i, 0.0));
        comb.push_back(at((0.01 * i) + 0.005, 0.1));
    }
    comb.push_back(at(0.4, -0.05));
    comb.push_back(at(0.0, -0.05));
    CHECK(SurfaceLoop::create(comb));
}
