#pragma once

#include <cfloat>
#include <cmath>
#include <limits>
#include <numbers>

// Bit-identical floating point on every platform and compiler.
//
// IEEE 754 requires +, -, *, / and sqrt to be correctly rounded, so they agree everywhere as long
// as the compiler neither fuses nor reorders them (-ffp-contract=off, no fast-math) and evaluates
// in double precision. The standard library's transcendental functions carry no such guarantee
// and differ between libm implementations, so anything that must reproduce exactly (world
// generation, simulation) uses the functions here instead. They are built only from correctly
// rounded operations and exact ones (floor, round, frexp, scalbn, fmod).
static_assert(std::numeric_limits<double>::is_iec559, "deterministic math needs IEEE 754 doubles");
// NOLINTNEXTLINE(misc-redundant-expression): the macro is what is being checked.
static_assert(FLT_EVAL_METHOD == 0, "deterministic math needs double evaluated as double (no x87)");

namespace ws::dmath {

inline constexpr double pi = std::numbers::pi;
inline constexpr double half_pi = std::numbers::pi / 2.0;
inline constexpr double two_pi = std::numbers::pi * 2.0;

// Accuracy is within a few ulp of the true value. Angles are reduced with a three-part pi/2,
// accurate to |x| < 2^20 * pi/2; larger angles stay deterministic but lose accuracy.
[[nodiscard]] double sin(double x) noexcept;
[[nodiscard]] double cos(double x) noexcept;

struct SinCos {
    double sin = 0.0;
    double cos = 0.0;
};
[[nodiscard]] SinCos sincos(double x) noexcept;

[[nodiscard]] double atan(double x) noexcept;
// Follows the standard's conventions for signed zeros and infinities.
[[nodiscard]] double atan2(double y, double x) noexcept;
// NaN outside [-1, 1].
[[nodiscard]] double asin(double x) noexcept;
[[nodiscard]] double acos(double x) noexcept;

[[nodiscard]] double exp(double x) noexcept;
// -inf at 0, NaN below 0.
[[nodiscard]] double log(double x) noexcept;
// exp(y * log(x)): relative error grows with |y * log(x)|, about 1e-13 for results in normal
// ranges. A negative base is allowed only with an integral exponent; otherwise NaN.
[[nodiscard]] double pow(double x, double y) noexcept;

// Correctly rounded or exact in IEEE 754; forwarded so callers need only one namespace.
[[nodiscard]] inline double sqrt(double x) noexcept {
    return std::sqrt(x);
}
[[nodiscard]] inline double floor(double x) noexcept {
    return std::floor(x);
}
[[nodiscard]] inline double abs(double x) noexcept {
    return std::fabs(x);
}

} // namespace ws::dmath
