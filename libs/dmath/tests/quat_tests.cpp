#include <ws/dmath/quat.hpp>

#include <ws/dmath/math.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>

namespace dm = ws::dmath;
using dm::Quat;
using dm::Vec3;

namespace {
bool near(const Vec3& a, const Vec3& b, double tolerance = 1e-15) {
    return dm::length(a - b) <= tolerance;
}
} // namespace

TEST_CASE("axis-angle rotations turn counter-clockwise", "[dmath][quat]") {
    const Quat quarter = dm::axis_angle(Vec3{.z = 1.0}, dm::half_pi);
    CHECK(near(dm::rotate(quarter, Vec3{.x = 1.0}), Vec3{.y = 1.0}));
    CHECK(near(dm::rotate(quarter, Vec3{.z = 2.0}), Vec3{.z = 2.0}));
    CHECK(near(dm::rotate(dm::conjugate(quarter), Vec3{.y = 1.0}), Vec3{.x = 1.0}));
    CHECK(dm::rotate(Quat{}, Vec3{.x = 3.0, .y = -1.0}) == Vec3{.x = 3.0, .y = -1.0});
}

TEST_CASE("composition applies the right operand first", "[dmath][quat]") {
    const Quat about_z = dm::axis_angle(Vec3{.z = 1.0}, dm::half_pi);
    const Quat about_x = dm::axis_angle(Vec3{.x = 1.0}, dm::half_pi);
    // x -> (z first) y -> (then x) z
    CHECK(near(dm::rotate(about_x * about_z, Vec3{.x = 1.0}), Vec3{.z = 1.0}));
}

TEST_CASE("renormalizing keeps long compositions rigid", "[dmath][quat]") {
    const Vec3 axis = dm::normalized(Vec3{.x = 1.0, .y = 2.0, .z = 3.0});
    const Quat step = dm::axis_angle(axis, 1e-3);
    Quat total{};
    for (int i = 0; i < 100'000; ++i) {
        total = dm::normalized(step * total);
    }
    const Vec3 v{.x = 0.3, .y = -0.4, .z = 0.5};
    CHECK(std::fabs(dm::length(dm::rotate(total, v)) - dm::length(v)) < 1e-13);
    // 100 radians about the axis.
    const Quat direct = dm::axis_angle(axis, 100.0);
    CHECK(near(dm::rotate(total, v), dm::rotate(direct, v), 1e-11));
    CHECK(dm::normalized(Quat{.w = 0.0}) == Quat{});
}
