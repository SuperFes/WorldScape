#include <ws/noise/simplex.hpp>

#include <ws/dmath/random.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <string>

using ws::noise::simplex3;

namespace {

// Simplex lattice coordinates (a, b, c) to world coordinates.
struct Point {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};
Point unskew(double a, double b, double c) {
    const double t = (a + b + c) / 6.0;
    return {.x = a - t, .y = b - t, .z = c - t};
}

} // namespace

TEST_CASE("simplex noise stays in [-1, 1] and uses the range", "[noise][simplex]") {
    ws::dmath::Rng rng(11);
    double largest = 0.0;
    double squares = 0.0;
    constexpr int n = 200'000;
    for (int i = 0; i < n; ++i) {
        const std::uint64_t seed = rng.next();
        const double x = rng.uniform(-1e5, 1e5);
        const double y = rng.uniform(-1e5, 1e5);
        const double z = rng.uniform(-1e5, 1e5);
        const double v = simplex3(seed, x, y, z);
        REQUIRE(std::fabs(v) <= 1.0);
        largest = std::fmax(largest, std::fabs(v));
        squares += v * v;
    }
    CHECK(largest > 0.9);
    const double rms = std::sqrt(squares / n);
    CHECK(rms > 0.3);
    CHECK(rms < 0.5);
}

TEST_CASE("simplex noise depends on the seed", "[noise][simplex]") {
    CHECK(simplex3(1, 0.3, 0.7, 0.1) == simplex3(1, 0.3, 0.7, 0.1));
    CHECK(simplex3(1, 0.3, 0.7, 0.1) != simplex3(2, 0.3, 0.7, 0.1));
}

// The six simplices of each cube meet on planes where a lattice coordinate is whole or two
// fractional parts are equal; a value that jumps there would tear the terrain.
TEST_CASE("simplex noise is continuous across simplex faces", "[noise][simplex]") {
    ws::dmath::Rng rng(12);
    constexpr double eps = 1e-9;
    double worst = 0.0;
    for (int i = 0; i < 20'000; ++i) {
        const std::uint64_t seed = rng.next();
        const double base_a = std::floor(rng.uniform(-100.0, 100.0));
        const double b_cell = std::floor(rng.uniform(-100.0, 100.0));
        const double b = b_cell + rng.uniform();
        const double c_cell = std::floor(rng.uniform(-100.0, 100.0));
        const double c = c_cell + rng.uniform();
        const double fb = b - std::floor(b);
        // Across the plane frac(a) == frac(b), then across the cube face frac(a) == 0.
        for (const double a : {base_a + fb, base_a}) {
            const Point lo = unskew(a - eps, b, c);
            const Point hi = unskew(a + eps, b, c);
            const double jump =
                std::fabs(simplex3(seed, lo.x, lo.y, lo.z) - simplex3(seed, hi.x, hi.y, hi.z));
            worst = std::fmax(worst, jump);
        }
    }
    INFO("largest change over 2e-9: " << worst);
    CHECK(worst < 1e-6);
}

TEST_CASE("simplex noise works far from the origin", "[noise][simplex]") {
    for (const double far : {1e7, -3e9, 1e12}) {
        const double v = simplex3(5, far + 0.25, far * 0.5, -far);
        CHECK(std::isfinite(v));
        CHECK(std::fabs(v) <= 1.0);
    }
}

// Generated worlds depend on these exact bits.
TEST_CASE("simplex noise is pinned", "[noise][simplex][determinism]") {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    ws::dmath::Rng rng(13);
    for (int i = 0; i < 100'000; ++i) {
        const std::uint64_t seed = rng.next() % 16;
        const double x = rng.uniform(-1e4, 1e4);
        const double y = rng.uniform(-1e4, 1e4);
        const double z = rng.uniform(-1e4, 1e4);
        const double v = simplex3(seed, x, y, z);
        h = (h ^ std::bit_cast<std::uint64_t>(v)) * 0x100000001b3ULL;
    }
    INFO("hash " << std::to_string(h));
    CHECK(h == 0xf0e2e20230f8f699ULL);
}
