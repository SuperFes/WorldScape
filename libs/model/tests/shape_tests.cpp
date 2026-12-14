#include <ws/model/shape.hpp>

#include <ws/dmath/random.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>

using namespace ws::model;
using Catch::Approx;

namespace {

Vec3 random_point(ws::dmath::Rng& rng, double extent) {
    const double x = rng.uniform(-extent, extent);
    const double y = rng.uniform(-extent, extent);
    const double z = rng.uniform(-extent, extent);
    return Vec3{.x = x, .y = y, .z = z};
}

Box random_box(ws::dmath::Rng& rng, double extent) {
    const Vec3 a = random_point(rng, extent);
    const Vec3 b = random_point(rng, extent);
    return Box{
        .min = {.x = std::fmin(a.x, b.x), .y = std::fmin(a.y, b.y), .z = std::fmin(a.z, b.z)},
        .max = {.x = std::fmax(a.x, b.x), .y = std::fmax(a.y, b.y), .z = std::fmax(a.z, b.z)}};
}

Vec3 point_in(ws::dmath::Rng& rng, const Box& box) {
    const double x = rng.uniform(box.min.x, box.max.x);
    const double y = rng.uniform(box.min.y, box.max.y);
    const double z = rng.uniform(box.min.z, box.max.z);
    return Vec3{.x = x, .y = y, .z = z};
}

} // namespace

TEST_CASE("shape distances are exact", "[model][shape]") {
    const Shape sphere = Sphere{.centre = {.x = 1, .y = 2, .z = 3}, .radius = 2.0};
    CHECK(distance(sphere, {1, 2, 3}) == -2.0);
    CHECK(distance(sphere, {1, 2, 8}) == 3.0);
    const Shape capsule =
        Capsule{.a = {.x = 0, .y = 0, .z = 0}, .b = {.x = 10, .y = 0, .z = 0}, .radius = 1.0};
    CHECK(distance(capsule, {5, 3, 0}) == 2.0);
    CHECK(distance(capsule, {-4, 0, 0}) == 3.0);
    CHECK(distance(capsule, {13, 4, 0}) == 4.0);
    const Shape point_capsule =
        Capsule{.a = {.x = 1, .y = 1, .z = 1}, .b = {.x = 1, .y = 1, .z = 1}, .radius = 1.0};
    CHECK(distance(point_capsule, {1, 1, 4}) == 2.0);
}

TEST_CASE("shape bounds hold the shape", "[model][shape]") {
    const Box s = bounds(Sphere{.centre = {.x = 1, .y = 2, .z = 3}, .radius = 2.0});
    CHECK(s == Box{.min = {-1, 0, 1}, .max = {3, 4, 5}});
    const Box c = bounds(
        Capsule{.a = {.x = 0, .y = 5, .z = 0}, .b = {.x = 10, .y = -5, .z = 2}, .radius = 1.0});
    CHECK(c == Box{.min = {-1, -6, -1}, .max = {11, 6, 3}});
}

TEST_CASE("distance ranges contain every distance in the box", "[model][shape]") {
    ws::dmath::Rng rng{17};
    for (int i = 0; i < 200; ++i) {
        const Vec3 a = random_point(rng, 20.0);
        const Vec3 b = random_point(rng, 20.0);
        const double radius = rng.uniform(0.1, 5.0);
        const Shape shape = (i % 2 == 0) ? Shape{Sphere{.centre = a, .radius = radius}}
                                         : Shape{Capsule{.a = a, .b = b, .radius = radius}};
        const Box box = random_box(rng, 25.0);
        const Interval range = distance_range(shape, box);
        REQUIRE(range.lo <= range.hi);
        for (int j = 0; j < 50; ++j) {
            const double d = distance(shape, point_in(rng, box));
            REQUIRE(d >= range.lo);
            REQUIRE(d <= range.hi);
        }
    }
}

TEST_CASE("degenerate shapes are invalid", "[model][shape]") {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(is_valid(Sphere{.centre = {}, .radius = 1.0}));
    CHECK_FALSE(is_valid(Sphere{.centre = {}, .radius = 0.0}));
    CHECK_FALSE(is_valid(Sphere{.centre = {nan, 0, 0}, .radius = 1.0}));
    CHECK_FALSE(is_valid(Capsule{.a = {}, .b = {1, 0, 0}, .radius = -1.0}));
    CHECK_FALSE(is_valid(Capsule{.a = {}, .b = {0, 0, nan}, .radius = 1.0}));
}

TEST_CASE("boxes intersect, expand and stand for everywhere", "[model][shape]") {
    const Box a{.min = {.x = 0, .y = 0, .z = 0}, .max = {.x = 1, .y = 1, .z = 1}};
    const Box b{.min = {.x = 2, .y = 0, .z = 0}, .max = {.x = 3, .y = 1, .z = 1}};
    CHECK_FALSE(a.intersects(b));
    CHECK(a.expanded(1.0).intersects(b));
    CHECK(Box::everywhere().intersects(a));
    CHECK(Box::everywhere().is_everywhere());
    CHECK_FALSE(a.is_everywhere());
    CHECK(a.expanded(0.5).min.x == Approx(-0.5));
}
