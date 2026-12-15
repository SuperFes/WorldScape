#include "arcs.hpp"

#include <ws/dmath/math.hpp>
#include <ws/model/surface_loop.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ws::model::detail {

using dmath::Vec3;

namespace {

constexpr double unit_tolerance = 1e-9;

} // namespace

Vec3 arc_normal(const Vec3& a, const Vec3& b) {
    return dmath::normalized(dmath::cross(a, b - a));
}

ArcPoint arc_point(const Vec3& a, const Vec3& b, const Vec3& normal, const Vec3& q) {
    const double height = dmath::dot(q, normal);
    const Vec3 flat = q - (normal * height);
    // Within the arc when the projection lies between its ends, seen about the normal.
    const bool past_a = dmath::dot(dmath::cross(a, flat), normal) >= 0.0;
    const bool before_b = dmath::dot(dmath::cross(flat, b), normal) >= 0.0;
    if (past_a && before_b && dmath::length(flat) > 0.0) {
        const double span = angle_between(a, b);
        const double along = std::clamp(angle_between(a, dmath::normalized(flat)) / span, 0.0, 1.0);
        return {.angle = dmath::atan2(std::abs(height), dmath::length(flat)), .along = along};
    }
    const double to_a = angle_between(q, a);
    const double to_b = angle_between(q, b);
    return to_b < to_a ? ArcPoint{.angle = to_b, .along = 1.0}
                       : ArcPoint{.angle = to_a, .along = 0.0};
}

Cap vertex_cap(std::span<const Vec3> directions) {
    Vec3 sum;
    for (const Vec3& d : directions) {
        sum = sum + d;
    }
    const double length = dmath::length(sum);
    if (!(length > unit_tolerance)) {
        return {.centre = Vec3{.x = 0.0, .y = 0.0, .z = 1.0}, .angle = std::numbers::pi};
    }
    Cap cap{.centre = sum * (1.0 / length), .angle = 0.0};
    for (const Vec3& d : directions) {
        cap.angle = std::max(cap.angle, angle_between(cap.centre, d));
    }
    return cap;
}

} // namespace ws::model::detail
