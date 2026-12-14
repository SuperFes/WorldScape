#include <ws/dmath/quat.hpp>

#include <ws/dmath/math.hpp>

#include <cmath>

namespace ws::dmath {

Quat axis_angle(const Vec3& axis, double angle) noexcept {
    const SinCos half = sincos(angle * 0.5);
    return {.w = half.cos, .x = axis.x * half.sin, .y = axis.y * half.sin, .z = axis.z * half.sin};
}

Quat normalized(const Quat& q) noexcept {
    const double len = std::sqrt((q.w * q.w) + (q.x * q.x) + (q.y * q.y) + (q.z * q.z));
    return len > 0.0 ? Quat{.w = q.w / len, .x = q.x / len, .y = q.y / len, .z = q.z / len}
                     : Quat{};
}

} // namespace ws::dmath
