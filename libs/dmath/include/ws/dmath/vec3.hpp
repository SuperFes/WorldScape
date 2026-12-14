#pragma once

#include <cmath>

namespace ws::dmath {

// Plain double-precision 3-vector. Every operation is built from correctly rounded arithmetic in
// a fixed order, so results are bit-identical everywhere.
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    friend constexpr bool operator==(const Vec3&, const Vec3&) noexcept = default;

    friend constexpr Vec3 operator+(const Vec3& a, const Vec3& b) noexcept {
        return {.x = a.x + b.x, .y = a.y + b.y, .z = a.z + b.z};
    }
    friend constexpr Vec3 operator-(const Vec3& a, const Vec3& b) noexcept {
        return {.x = a.x - b.x, .y = a.y - b.y, .z = a.z - b.z};
    }
    friend constexpr Vec3 operator-(const Vec3& a) noexcept {
        return {.x = -a.x, .y = -a.y, .z = -a.z};
    }
    friend constexpr Vec3 operator*(const Vec3& a, double s) noexcept {
        return {.x = a.x * s, .y = a.y * s, .z = a.z * s};
    }
    friend constexpr Vec3 operator*(double s, const Vec3& a) noexcept { return a * s; }
    friend constexpr Vec3 operator/(const Vec3& a, double s) noexcept {
        return {.x = a.x / s, .y = a.y / s, .z = a.z / s};
    }
};

[[nodiscard]] constexpr double dot(const Vec3& a, const Vec3& b) noexcept {
    return (a.x * b.x) + (a.y * b.y) + (a.z * b.z);
}

[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) noexcept {
    return {.x = (a.y * b.z) - (a.z * b.y),
            .y = (a.z * b.x) - (a.x * b.z),
            .z = (a.x * b.y) - (a.y * b.x)};
}

// a . (b x c): six times the signed volume of the tetrahedron (0, a, b, c).
[[nodiscard]] constexpr double triple(const Vec3& a, const Vec3& b, const Vec3& c) noexcept {
    return dot(a, cross(b, c));
}

[[nodiscard]] inline double length(const Vec3& a) noexcept {
    return std::sqrt(dot(a, a));
}

// The zero vector stays zero rather than becoming NaN.
[[nodiscard]] inline Vec3 normalized(const Vec3& a) noexcept {
    const double len = length(a);
    return len > 0.0 ? a / len : a;
}

} // namespace ws::dmath
