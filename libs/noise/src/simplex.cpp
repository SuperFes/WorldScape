#include <ws/noise/simplex.hpp>

#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ws::noise {
namespace {

struct Gradient {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

constexpr std::size_t gradient_count = 64;

// Evenly spread unit vectors (a Fibonacci lattice), so no direction is favoured the way the
// classic 12 cube-edge gradients favour the axes.
std::array<Gradient, gradient_count> make_gradients() noexcept {
    std::array<Gradient, gradient_count> table{};
    const double golden_angle = dmath::pi * (3.0 - dmath::sqrt(5.0));
    for (std::size_t i = 0; i < gradient_count; ++i) {
        const auto fi = static_cast<double>(i);
        const double z = 1.0 - (((2.0 * fi) + 1.0) / static_cast<double>(gradient_count));
        const double r = dmath::sqrt(1.0 - (z * z));
        const dmath::SinCos sc = dmath::sincos(fi * golden_angle);
        table.at(i) = Gradient{.x = r * sc.cos, .y = r * sc.sin, .z = z};
    }
    return table;
}

const std::array<Gradient, gradient_count>& gradients() noexcept {
    static const std::array<Gradient, gradient_count> table = make_gradients();
    return table;
}

constexpr double skew = 1.0 / 3.0;
constexpr double unskew = 1.0 / 6.0;
// 0.5, not the classic 0.6: a corner's influence must end before any simplex that does not
// contain it, or the noise jumps across simplex faces.
constexpr double radius_squared = 0.5;
// The largest |sum| of corner contributions found by random search with hill climbing is
// 0.009284; the clamp keeps [-1, 1] guaranteed beyond anything the search reached.
constexpr double normalize = 1.0 / 0.0093;

double corner(std::uint64_t seed, std::int64_t i, std::int64_t j, std::int64_t k, double x,
              double y, double z) noexcept {
    double t = radius_squared - ((x * x) + (y * y) + (z * z));
    if (t <= 0.0) {
        return 0.0;
    }
    t *= t;
    const Gradient& g = gradients().at(dmath::hash(seed, i, j, k) % gradient_count);
    return t * t * ((g.x * x) + (g.y * y) + (g.z * z));
}

} // namespace

double simplex3(std::uint64_t seed, double x, double y, double z) noexcept {
    const double s = (x + y + z) * skew;
    const double fi = std::floor(x + s);
    const double fj = std::floor(y + s);
    const double fk = std::floor(z + s);
    const double t = (fi + fj + fk) * unskew;
    const double x0 = x - (fi - t);
    const double y0 = y - (fj - t);
    const double z0 = z - (fk - t);
    const auto i = static_cast<std::int64_t>(fi);
    const auto j = static_cast<std::int64_t>(fj);
    const auto k = static_cast<std::int64_t>(fk);

    // The cube [i, i+1)^3 splits into six simplices; the coordinate order picks one, given by
    // the lattice steps to its second and third corners.
    struct Step {
        std::int64_t i = 0;
        std::int64_t j = 0;
        std::int64_t k = 0;
    };
    Step first;
    Step second;
    if (x0 >= y0) {
        if (y0 >= z0) {
            first = {.i = 1, .j = 0, .k = 0};
            second = {.i = 1, .j = 1, .k = 0};
        } else if (x0 >= z0) {
            first = {.i = 1, .j = 0, .k = 0};
            second = {.i = 1, .j = 0, .k = 1};
        } else {
            first = {.i = 0, .j = 0, .k = 1};
            second = {.i = 1, .j = 0, .k = 1};
        }
    } else if (y0 < z0) {
        first = {.i = 0, .j = 0, .k = 1};
        second = {.i = 0, .j = 1, .k = 1};
    } else if (x0 < z0) {
        first = {.i = 0, .j = 1, .k = 0};
        second = {.i = 0, .j = 1, .k = 1};
    } else {
        first = {.i = 0, .j = 1, .k = 0};
        second = {.i = 1, .j = 1, .k = 0};
    }

    // Corner c of the simplex sits at lattice step s, offset from the first corner by
    // s - c * unskew in unskewed space.
    const auto at = [&](const Step& step, double c) {
        const double shift = c * unskew;
        return corner(
            seed, i + step.i, j + step.j, k + step.k, x0 - (static_cast<double>(step.i) - shift),
            y0 - (static_cast<double>(step.j) - shift), z0 - (static_cast<double>(step.k) - shift));
    };
    const double n =
        at(Step{}, 0.0) + at(first, 1.0) + at(second, 2.0) + at(Step{.i = 1, .j = 1, .k = 1}, 3.0);
    return std::clamp(n * normalize, -1.0, 1.0);
}

} // namespace ws::noise
