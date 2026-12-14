#include <ws/dmath/vec3.hpp>

#include <catch2/catch_test_macros.hpp>

using ws::dmath::Vec3;

TEST_CASE("vector arithmetic", "[dmath][vec3]") {
    constexpr Vec3 a{.x = 1.0, .y = 2.0, .z = 3.0};
    constexpr Vec3 b{.x = -4.0, .y = 0.5, .z = 2.0};
    STATIC_CHECK(a + b == Vec3{.x = -3.0, .y = 2.5, .z = 5.0});
    STATIC_CHECK(a - b == Vec3{.x = 5.0, .y = 1.5, .z = 1.0});
    STATIC_CHECK(-a == Vec3{.x = -1.0, .y = -2.0, .z = -3.0});
    STATIC_CHECK(a * 2.0 == 2.0 * a);
    STATIC_CHECK(a / 2.0 == Vec3{.x = 0.5, .y = 1.0, .z = 1.5});
    STATIC_CHECK(ws::dmath::dot(a, b) == 3.0);
    STATIC_CHECK(ws::dmath::cross(Vec3{.x = 1.0}, Vec3{.y = 1.0}) == Vec3{.z = 1.0});
    STATIC_CHECK(ws::dmath::triple(Vec3{.x = 1.0}, Vec3{.y = 1.0}, Vec3{.z = 1.0}) == 1.0);
}

TEST_CASE("length and normalization", "[dmath][vec3]") {
    CHECK(ws::dmath::length(Vec3{.x = 3.0, .y = 4.0}) == 5.0);
    CHECK(ws::dmath::normalized(Vec3{.z = -7.0}) == Vec3{.z = -1.0});
    CHECK(ws::dmath::normalized(Vec3{}) == Vec3{});
}
