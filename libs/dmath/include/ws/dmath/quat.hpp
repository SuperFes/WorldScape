#pragma once

#include <ws/dmath/vec3.hpp>

namespace ws::dmath {

// Unit quaternion for rotations. Composing many small rotations drifts off unit length through
// rounding; renormalize after each composition to keep it a pure rotation.
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    friend constexpr bool operator==(const Quat&, const Quat&) noexcept = default;

    // a * b applies b first, then a.
    friend constexpr Quat operator*(const Quat& a, const Quat& b) noexcept {
        return {.w = (a.w * b.w) - (a.x * b.x) - (a.y * b.y) - (a.z * b.z),
                .x = (a.w * b.x) + (a.x * b.w) + (a.y * b.z) - (a.z * b.y),
                .y = (a.w * b.y) - (a.x * b.z) + (a.y * b.w) + (a.z * b.x),
                .z = (a.w * b.z) + (a.x * b.y) - (a.y * b.x) + (a.z * b.w)};
    }
};

// Rotation by `angle` radians counter-clockwise about the unit vector `axis`.
[[nodiscard]] Quat axis_angle(const Vec3& axis, double angle) noexcept;

[[nodiscard]] constexpr Quat conjugate(const Quat& q) noexcept {
    return {.w = q.w, .x = -q.x, .y = -q.y, .z = -q.z};
}

[[nodiscard]] Quat normalized(const Quat& q) noexcept;

// q v q*, expanded: v + 2w (u x v) + 2 u x (u x v) with u the vector part.
[[nodiscard]] constexpr Vec3 rotate(const Quat& q, const Vec3& v) noexcept {
    const Vec3 u{.x = q.x, .y = q.y, .z = q.z};
    const Vec3 t = cross(u, v) * 2.0;
    return v + (t * q.w) + cross(u, t);
}

} // namespace ws::dmath
