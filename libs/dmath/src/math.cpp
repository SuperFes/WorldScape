#include <ws/dmath/math.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <numbers>

// Polynomials, constants and reduction steps follow fdlibm (by way of musl), which carries:
//
//   Copyright (C) 1993 by Sun Microsystems, Inc. All rights reserved.
//   Developed at SunPro, a Sun Microsystems, Inc. business.
//   Permission to use, copy, modify, and distribute this software is freely granted, provided
//   that this notice is preserved.
//
// Bit manipulation in the originals is replaced with exact standard operations (round, frexp,
// scalbn, fmod) so every step is portable and defined.

namespace ws::dmath {
namespace {

constexpr double nan = std::numeric_limits<double>::quiet_NaN();
constexpr double inf = std::numeric_limits<double>::infinity();

// ---- sin / cos -------------------------------------------------------------------------------

constexpr double inv_pio2 = 6.36619772367581382433e-01;
constexpr double pio2_1 = 1.57079632673412561417e+00;
constexpr double pio2_2 = 6.07710050630396597660e-11;
constexpr double pio2_3 = 2.02226624871116645580e-21;
constexpr double pio2_3t = 8.47842766036889956997e-32;
constexpr double pio4 = 7.85398163397448278999e-01;

// x - n*pi/2 as hi + lo, with n's quadrant (n mod 4).
struct Reduced {
    double hi = 0.0;
    double lo = 0.0;
    int quadrant = 0;
};

Reduced reduce_half_pi(double x) noexcept {
    if (std::fabs(x) <= pio4) {
        return {.hi = x, .lo = 0.0, .quadrant = 0};
    }
    const double n = std::round(x * inv_pio2);
    // pio2_1, pio2_2 and pio2_3 have 33 significant bits, so n * pio2_k is exact for |n| < 2^20.
    // Each step removes the next part of pi/2; the last carries its rounding error and the tail.
    double t = x - (n * pio2_1);
    double r = t - (n * pio2_2);
    t = r;
    const double w3 = n * pio2_3;
    r = t - w3;
    const double w = (n * pio2_3t) - ((t - r) - w3);
    const double hi = r - w;
    const double lo = (r - hi) - w;
    double q = std::fmod(n, 4.0);
    if (q < 0.0) {
        q += 4.0;
    }
    return {.hi = hi, .lo = lo, .quadrant = static_cast<int>(q)};
}

// sin(x + y) for |x| <= pi/4, y the tail of x.
double kernel_sin(double x, double y) noexcept {
    constexpr double s1 = -1.66666666666666324348e-01;
    constexpr double s2 = 8.33333333332248946124e-03;
    constexpr double s3 = -1.98412698298579493134e-04;
    constexpr double s4 = 2.75573137070700676789e-06;
    constexpr double s5 = -2.50507602534068634195e-08;
    constexpr double s6 = 1.58969099521155010221e-10;
    const double z = x * x;
    const double w = z * z;
    const double r = s2 + (z * (s3 + (z * s4))) + (z * w * (s5 + (z * s6)));
    const double v = z * x;
    return x - (((z * ((0.5 * y) - (v * r))) - y) - (v * s1));
}

// cos(x + y) for |x| <= pi/4, y the tail of x.
double kernel_cos(double x, double y) noexcept {
    constexpr double c1 = 4.16666666666666019037e-02;
    constexpr double c2 = -1.38888888888741095749e-03;
    constexpr double c3 = 2.48015872894767294178e-05;
    constexpr double c4 = -2.75573143513906633035e-07;
    constexpr double c5 = 2.08757232129817482790e-09;
    constexpr double c6 = -1.13596475577881948265e-11;
    const double z = x * x;
    double w = z * z;
    const double r = (z * (c1 + (z * (c2 + (z * c3))))) + (w * w * (c4 + (z * (c5 + (z * c6)))));
    const double hz = 0.5 * z;
    w = 1.0 - hz;
    return w + (((1.0 - w) - hz) + ((z * r) - (x * y)));
}

// ---- atan ------------------------------------------------------------------------------------

constexpr std::array<double, 4> atan_hi = {4.63647609000806093515e-01, 7.85398163397448278999e-01,
                                           9.82793723247329054082e-01, 1.57079632679489655800e+00};
constexpr std::array<double, 4> atan_lo = {2.26987774529616870924e-17, 3.06161699786838301793e-17,
                                           1.39033110312309984516e-17, 6.12323399573676603587e-17};

double atan_series(double x) noexcept {
    constexpr std::array<double, 11> at = {
        3.33333333333329318027e-01,  -1.99999999998764832476e-01, 1.42857142725034663711e-01,
        -1.11111104054623557880e-01, 9.09088713343650656196e-02,  -7.69187620504482999495e-02,
        6.66107313738753120669e-02,  -5.83357013379057348645e-02, 4.97687799461593236017e-02,
        -3.65315727442169155270e-02, 1.62858201153657823623e-02};
    const double z = x * x;
    const double w = z * z;
    const double s1 =
        z * (at[0] + (w * (at[2] + (w * (at[4] + (w * (at[6] + (w * (at[8] + (w * at[10]))))))))));
    const double s2 = w * (at[1] + (w * (at[3] + (w * (at[5] + (w * (at[7] + (w * at[9]))))))));
    return x * (s1 + s2);
}

// ---- exp / log -------------------------------------------------------------------------------

// ln2 split so that k * ln2_hi is exact for the k exp and log produce.
constexpr double ln2_hi = 6.93147180369123816490e-01; // NOLINT(modernize-use-std-numbers)
constexpr double ln2_lo = 1.90821492927058770002e-10;
constexpr double inv_ln2 = std::numbers::log2e;

} // namespace

double sin(double x) noexcept {
    if (!std::isfinite(x)) {
        return nan;
    }
    const Reduced r = reduce_half_pi(x);
    switch (r.quadrant) {
    case 0:
        return kernel_sin(r.hi, r.lo);
    case 1:
        return kernel_cos(r.hi, r.lo);
    case 2:
        return -kernel_sin(r.hi, r.lo);
    default:
        return -kernel_cos(r.hi, r.lo);
    }
}

double cos(double x) noexcept {
    if (!std::isfinite(x)) {
        return nan;
    }
    const Reduced r = reduce_half_pi(x);
    switch (r.quadrant) {
    case 0:
        return kernel_cos(r.hi, r.lo);
    case 1:
        return -kernel_sin(r.hi, r.lo);
    case 2:
        return -kernel_cos(r.hi, r.lo);
    default:
        return kernel_sin(r.hi, r.lo);
    }
}

SinCos sincos(double x) noexcept {
    if (!std::isfinite(x)) {
        return {.sin = nan, .cos = nan};
    }
    const Reduced r = reduce_half_pi(x);
    const double s = kernel_sin(r.hi, r.lo);
    const double c = kernel_cos(r.hi, r.lo);
    switch (r.quadrant) {
    case 0:
        return {.sin = s, .cos = c};
    case 1:
        return {.sin = c, .cos = -s};
    case 2:
        return {.sin = -s, .cos = -c};
    default:
        return {.sin = -c, .cos = s};
    }
}

double atan(double x) noexcept {
    if (std::isnan(x)) {
        return x;
    }
    const double a = std::fabs(x);
    if (a >= 0x1p66) {
        return std::copysign(atan_hi[3] + atan_lo[3], x);
    }
    if (a < 0.4375) {
        return a < 0x1p-27 ? x : x - atan_series(x);
    }
    std::size_t id = 0;
    double t = 0.0;
    if (a < 1.1875) {
        if (a < 0.6875) {
            id = 0;
            t = ((2.0 * a) - 1.0) / (2.0 + a);
        } else {
            id = 1;
            t = (a - 1.0) / (a + 1.0);
        }
    } else if (a < 2.4375) {
        id = 2;
        t = (a - 1.5) / (1.0 + (1.5 * a));
    } else {
        id = 3;
        t = -1.0 / a;
    }
    const double z = atan_hi.at(id) - ((atan_series(t) - atan_lo.at(id)) - t);
    return std::copysign(z, x);
}

double atan2(double y, double x) noexcept {
    constexpr double pi_lo = 1.2246467991473531772e-16;
    if (std::isnan(x) || std::isnan(y)) {
        return x + y;
    }
    const bool y_neg = std::signbit(y);
    const bool x_neg = std::signbit(x);
    if (y == 0.0) {
        // atan2(+-0, +x) = +-0 and atan2(+-0, -x) = +-pi, including x = -0.
        return x_neg ? std::copysign(pi, y) : y;
    }
    if (x == 0.0) {
        return std::copysign(half_pi, y);
    }
    if (std::isinf(x)) {
        if (std::isinf(y)) {
            return std::copysign(x_neg ? 3.0 * pio4 : pio4, y);
        }
        return x_neg ? std::copysign(pi, y) : std::copysign(0.0, y);
    }
    if (std::isinf(y)) {
        return std::copysign(half_pi, y);
    }
    // |y/x| may overflow to inf (atan gives pi/2) or underflow to 0; both stay accurate.
    const double z = atan(std::fabs(y / x));
    if (!x_neg) {
        return y_neg ? -z : z;
    }
    return y_neg ? (z - pi_lo) - pi : pi - (z - pi_lo);
}

double asin(double x) noexcept {
    if (!(std::fabs(x) <= 1.0)) {
        return nan;
    }
    return atan2(x, std::sqrt((1.0 - x) * (1.0 + x)));
}

double acos(double x) noexcept {
    if (!(std::fabs(x) <= 1.0)) {
        return nan;
    }
    return atan2(std::sqrt((1.0 - x) * (1.0 + x)), x);
}

double exp(double x) noexcept {
    constexpr double overflow = 7.09782712893383973096e+02;
    constexpr double underflow = -7.45133219101941108420e+02;
    constexpr double p1 = 1.66666666666666019037e-01;
    constexpr double p2 = -2.77777777770155933842e-03;
    constexpr double p3 = 6.61375632143793436117e-05;
    constexpr double p4 = -1.65339022054652515390e-06;
    constexpr double p5 = 4.13813679705723846039e-08;
    if (std::isnan(x)) {
        return x;
    }
    if (x > overflow) {
        return inf;
    }
    if (x < underflow) {
        return 0.0;
    }
    const double a = std::fabs(x);
    if (a < 0x1p-28) {
        return 1.0 + x;
    }
    // x = k*ln2 + r with |r| <= ln2/2, r held as hi - lo.
    double k = 0.0;
    double hi = x;
    double lo = 0.0;
    if (a > 0.5 * ln2_hi) {
        k = std::round(x * inv_ln2);
        hi = x - (k * ln2_hi);
        lo = k * ln2_lo;
    }
    const double r = hi - lo;
    const double rr = r * r;
    const double c = r - (rr * (p1 + (rr * (p2 + (rr * (p3 + (rr * (p4 + (rr * p5)))))))));
    const double y = 1.0 + ((((r * c) / (2.0 - c)) - lo) + hi);
    return std::scalbn(y, static_cast<int>(k));
}

double log(double x) noexcept {
    constexpr double lg1 = 6.666666666666735130e-01;
    constexpr double lg2 = 3.999999999940941908e-01;
    constexpr double lg3 = 2.857142874366239149e-01;
    constexpr double lg4 = 2.222219843214978396e-01;
    constexpr double lg5 = 1.818357216161805012e-01;
    constexpr double lg6 = 1.531383769920937332e-01;
    constexpr double lg7 = 1.479819860511658591e-01;
    constexpr double sqrt_half = 7.07106781186547524401e-01;
    if (std::isnan(x) || x < 0.0) {
        return nan;
    }
    if (x == 0.0) {
        return -inf;
    }
    if (std::isinf(x)) {
        return x;
    }
    // x = m * 2^e with m in [sqrt(2)/2, sqrt(2)); frexp and the doubling are exact.
    int e = 0;
    double m = std::frexp(x, &e);
    if (m < sqrt_half) {
        m *= 2.0;
        --e;
    }
    const double f = m - 1.0;
    const double hfsq = 0.5 * f * f;
    const double s = f / (2.0 + f);
    const double z = s * s;
    const double w = z * z;
    const double t1 = w * (lg2 + (w * (lg4 + (w * lg6))));
    const double t2 = z * (lg1 + (w * (lg3 + (w * (lg5 + (w * lg7))))));
    const auto dk = static_cast<double>(e);
    return (s * (hfsq + t2 + t1)) + (dk * ln2_lo) - hfsq + f + (dk * ln2_hi);
}

double pow(double x, double y) noexcept {
    if (y == 0.0) {
        return 1.0;
    }
    if (std::isnan(x) || std::isnan(y)) {
        return nan;
    }
    if (x == 0.0) {
        return y > 0.0 ? 0.0 : inf;
    }
    if (x > 0.0) {
        return exp(y * log(x));
    }
    if (std::floor(y) != y) {
        return nan;
    }
    const double magnitude = exp(y * log(-x));
    return std::fmod(y, 2.0) == 0.0 ? magnitude : -magnitude;
}

} // namespace ws::dmath
