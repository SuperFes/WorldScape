#include <ws/noise/fractal.hpp>

#include <ws/dmath/random.hpp>
#include <ws/testing/assertions.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <string>

using namespace ws::noise;
using ws::testing::AssertionFailure;

namespace {
constexpr Fractal six{.octaves = 6, .frequency = 0.01, .lacunarity = 2.0, .gain = 0.5};
} // namespace

TEST_CASE("the amplitude bound sums every octave", "[noise][fractal]") {
    CHECK(amplitude_bound(six) == 1.96875);
    CHECK(amplitude_bound(
              Fractal{.octaves = 3, .frequency = 1.0, .lacunarity = 3.0, .gain = 1.0}) == 3.0);
}

TEST_CASE("fractal values respect the bound", "[noise][fractal]") {
    ws::dmath::Rng rng(21);
    const double bound = amplitude_bound(six);
    for (int i = 0; i < 50'000; ++i) {
        const double x = rng.uniform(-1e5, 1e5);
        const double y = rng.uniform(-1e5, 1e5);
        const double z = rng.uniform(-1e5, 1e5);
        const double f = fbm(7, six, x, y, z);
        REQUIRE(std::fabs(f) <= bound);
        const double r = ridged(7, six, x, y, z);
        REQUIRE(r >= 0.0);
        REQUIRE(r <= bound);
    }
}

TEST_CASE("the cutoff drops octaves it cannot represent", "[noise][fractal]") {
    Fractal four = six;
    four.octaves = 4;
    // Octave 3 runs at 0.08 cycles per unit; a cutoff of twice that keeps it whole and removes
    // octave 4 entirely, matching a four-octave fractal exactly.
    const double cutoff = 2.0 * 0.08;
    ws::dmath::Rng rng(22);
    for (int i = 0; i < 1'000; ++i) {
        const double x = rng.uniform(-1e4, 1e4);
        const double y = rng.uniform(-1e4, 1e4);
        const double z = rng.uniform(-1e4, 1e4);
        CHECK(fbm(3, six, x, y, z, cutoff) == fbm(3, four, x, y, z));
        CHECK(ridged(3, six, x, y, z, cutoff) == ridged(3, four, x, y, z));
        CHECK(fbm(3, six, x, y, z, 0.01) == 0.0);
        CHECK(fbm(3, six, x, y, z, 1e9) == fbm(3, six, x, y, z));
    }
}

TEST_CASE("an octave fades in as the cutoff rises", "[noise][fractal]") {
    Fractal one = six;
    one.octaves = 1;
    const double full = fbm(4, one, 12.3, -45.6, 78.9);
    REQUIRE(full != 0.0);
    double previous = 0.0;
    for (const double cutoff : {0.0101, 0.012, 0.015, 0.018, 0.0199}) {
        const double faded = fbm(4, one, 12.3, -45.6, 78.9, cutoff);
        CHECK(std::fabs(faded) > std::fabs(previous));
        CHECK(std::fabs(faded) < std::fabs(full));
        previous = faded;
    }
    CHECK(fbm(4, one, 12.3, -45.6, 78.9, 0.02) == full);
}

TEST_CASE("each octave is read turned away from the axes", "[noise][fractal]") {
    // Unturned, gradient noise is zero at every integer point along an axis.
    const Fractal one{.octaves = 1, .frequency = 1.0, .lacunarity = 2.0, .gain = 0.5};
    int zeros = 0;
    for (int k = 1; k <= 8; ++k) {
        zeros += fbm(6, one, static_cast<double>(k), 0.0, 0.0) == 0.0 ? 1 : 0;
    }
    CHECK(zeros < 8);
    // The origin lies on every turned lattice alike.
    CHECK(fbm(6, six, 0.0, 0.0, 0.0) == 0.0);
}

TEST_CASE("ridged crests run just off where octaves cross zero", "[noise][fractal]") {
    const Fractal one{.octaves = 1, .frequency = 0.37, .lacunarity = 2.0, .gain = 0.5};
    ws::dmath::Rng rng(24);
    for (int i = 0; i < 1'000; ++i) {
        const double x = rng.uniform(-1e3, 1e3);
        const double y = rng.uniform(-1e3, 1e3);
        const double z = rng.uniform(-1e3, 1e3);
        const double n = fbm(8, one, x, y, z);
        const double crest = 1.0 - (std::fabs(n - 0.2) / 1.2);
        REQUIRE(ridged(8, one, x, y, z) == crest * crest);
    }
    // Zero, as at every lattice point, is below a crest.
    CHECK(ridged(8, one, 0.0, 0.0, 0.0) < 0.7);
}

TEST_CASE("invalid fractal parameters are refused", "[noise][fractal]") {
    const ws::testing::ThrowingAssertions guard;
    Fractal bad = six;
    bad.octaves = 0;
    CHECK_THROWS_AS(amplitude_bound(bad), AssertionFailure);
    bad = six;
    bad.lacunarity = 1.0;
    CHECK_THROWS_AS(fbm(1, bad, 0.0, 0.0, 0.0), AssertionFailure);
    bad = six;
    bad.gain = 0.0;
    CHECK_THROWS_AS(ridged(1, bad, 0.0, 0.0, 0.0), AssertionFailure);
    bad = six;
    bad.frequency = -1.0;
    CHECK_THROWS_AS(fbm(1, bad, 0.0, 0.0, 0.0), AssertionFailure);
}

// Generated worlds depend on these exact bits.
TEST_CASE("fractal noise is pinned", "[noise][fractal][determinism]") {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    ws::dmath::Rng rng(23);
    for (int i = 0; i < 20'000; ++i) {
        const double x = rng.uniform(-1e5, 1e5);
        const double y = rng.uniform(-1e5, 1e5);
        const double z = rng.uniform(-1e5, 1e5);
        h = (h ^ std::bit_cast<std::uint64_t>(fbm(9, six, x, y, z, 0.3))) * 0x100000001b3ULL;
        h = (h ^ std::bit_cast<std::uint64_t>(ridged(9, six, x, y, z))) * 0x100000001b3ULL;
    }
    INFO("hash " << std::to_string(h));
    CHECK(h == 0x3d7c28c9457f3db9ULL);
}
