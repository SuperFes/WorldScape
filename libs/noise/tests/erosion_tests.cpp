#include <ws/noise/erosion.hpp>

#include <ws/dmath/random.hpp>
#include <ws/dmath/vec3.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>

using namespace ws::noise;
using ws::dmath::Vec3;

namespace {

constexpr Fractal gullies{.octaves = 6, .frequency = 0.01, .lacunarity = 2.0, .gain = 0.5};
constexpr Vec3 up{.x = 0.0, .y = 0.0, .z = 1.0};

Vec3 random_point(ws::dmath::Rng& rng, double extent) {
    return {.x = rng.uniform(-extent, extent),
            .y = rng.uniform(-extent, extent),
            .z = rng.uniform(-extent, extent)};
}

Vec3 random_direction(ws::dmath::Rng& rng) {
    for (;;) {
        const Vec3 v = random_point(rng, 1.0);
        const double l = ws::dmath::length(v);
        if (l > 0.1 && l <= 1.0) {
            return v / l;
        }
    }
}

// Ground on the plane z = 0 rising towards +x with `steepness`.
ErosionGround slope_at(const Vec3& p, double steepness) {
    return {.point = p,
            .up = up,
            .slope = {.x = steepness, .y = 0.0, .z = 0.0},
            .crest = 0.0,
            .full_slope = 0.5};
}

} // namespace

TEST_CASE("phacelle stripes stay within the unit circle and repeat exactly", "[noise][erosion]") {
    ws::dmath::Rng rng(3);
    for (int i = 0; i < 20'000; ++i) {
        const Vec3 p = random_point(rng, 1e4);
        const Vec3 across = random_direction(rng);
        const Stripes s = phacelle(11, p, across);
        REQUIRE((s.cosine * s.cosine) + (s.sine * s.sine) <= 1.0 + 1e-12);
        const Stripes again = phacelle(11, p, across);
        REQUIRE(again.cosine == s.cosine);
        REQUIRE(again.sine == s.sine);
    }
    const Vec3 p{.x = 3.3, .y = -1.7, .z = 0.4};
    const Vec3 across{.x = 1.0, .y = 0.0, .z = 0.0};
    CHECK(phacelle(11, p, across).cosine != phacelle(12, p, across).cosine);
}

TEST_CASE("phacelle stripes vary across and run along", "[noise][erosion]") {
    ws::dmath::Rng rng(5);
    constexpr double step = 1e-3;
    double varying = 0.0;
    double running = 0.0;
    for (int i = 0; i < 5'000; ++i) {
        const Vec3 p = random_point(rng, 1e3);
        const Vec3 across = random_direction(rng);
        const Vec3 along = ws::dmath::normalized(ws::dmath::cross(across, random_direction(rng)));
        const double here = phacelle(2, p, across).cosine;
        varying += std::fabs(phacelle(2, p + (across * step), across).cosine - here);
        running += std::fabs(phacelle(2, p + (along * step), across).cosine - here);
    }
    CHECK(running < 0.25 * varying);
}

TEST_CASE("phacelle stripes have no seams between cells", "[noise][erosion]") {
    ws::dmath::Rng rng(8);
    constexpr double step = 1e-7;
    for (int i = 0; i < 50'000; ++i) {
        const Vec3 p = random_point(rng, 100.0);
        const Vec3 across = random_direction(rng);
        const Vec3 move = random_direction(rng) * step;
        const Stripes a = phacelle(4, p, across);
        const Stripes b = phacelle(4, p + move, across);
        REQUIRE(std::fabs(a.cosine - b.cosine) < 1e3 * step);
        REQUIRE(std::fabs(a.sine - b.sine) < 1e3 * step);
    }
}

TEST_CASE("erosion leaves flat ground alone and stays within its bound", "[noise][erosion]") {
    ws::dmath::Rng rng(13);
    const double bound = amplitude_bound(gullies);
    for (int i = 0; i < 20'000; ++i) {
        const Vec3 p = random_point(rng, 1e4);
        REQUIRE(erosion(9, gullies, slope_at(p, 0.0)) == 0.0);
        ErosionGround g = slope_at(p, rng.uniform(0.0, 3.0));
        g.crest = rng.uniform(-1.0, 1.0);
        REQUIRE(std::fabs(erosion(9, gullies, g)) <= bound);
    }
}

TEST_CASE("erosion wears gullies down the slope, branching as they go", "[noise][erosion]") {
    // How much the erosion changes a few metres across the slope and down it.
    const auto changes = [](const Fractal& fractal) {
        ws::dmath::Rng rng(21);
        double across = 0.0;
        double down = 0.0;
        for (int i = 0; i < 4'000; ++i) {
            const Vec3 p = random_point(rng, 1e4);
            const double here = erosion(1, fractal, slope_at(p, 1.0));
            across += std::fabs(erosion(1, fractal, slope_at(p + Vec3{.y = 1.0}, 1.0)) - here);
            down += std::fabs(erosion(1, fractal, slope_at(p + Vec3{.x = 1.0}, 1.0)) - here);
        }
        return down / across;
    };
    Fractal largest = gullies;
    largest.octaves = 1;
    // The largest gullies run straight down; smaller ones branch off their sides at an angle.
    CHECK(changes(largest) < 0.2);
    CHECK(changes(gullies) < 0.8);
}

TEST_CASE("erosion wears steeper ground deeper", "[noise][erosion]") {
    ws::dmath::Rng rng(22);
    double previous = 0.0;
    for (const double steepness : {0.05, 0.2, 0.5}) {
        double total = 0.0;
        for (int i = 0; i < 4'000; ++i) {
            total += std::fabs(erosion(1, gullies, slope_at(random_point(rng, 1e4), steepness)));
        }
        CHECK(total > 1.2 * previous);
        previous = total;
    }
}

TEST_CASE("erosion is continuous as the ground and its slope change", "[noise][erosion]") {
    ws::dmath::Rng rng(34);
    constexpr double step = 1e-6;
    // A slope turning and steepening across the plane, as on real ground.
    const auto ground = [](const Vec3& p) {
        return ErosionGround{.point = p,
                             .up = up,
                             .slope = {.x = std::cos(p.y * 0.003), .y = std::sin(p.x * 0.002)},
                             .crest = std::sin(p.x * 0.001),
                             .full_slope = 0.8};
    };
    for (int i = 0; i < 50'000; ++i) {
        const Vec3 p = random_point(rng, 2e3);
        const Vec3 q = p + (random_direction(rng) * step);
        REQUIRE(std::fabs(erosion(6, gullies, ground(p)) - erosion(6, gullies, ground(q))) <
                1e3 * step);
    }
}

TEST_CASE("erosion octaves past the cutoff give way to the larger gullies", "[noise][erosion]") {
    ws::dmath::Rng rng(55);
    for (int i = 0; i < 2'000; ++i) {
        const ErosionGround g = slope_at(random_point(rng, 1e4), 1.0);
        // Below the first octave nothing shows, and far above the last everything does.
        REQUIRE(erosion(3, gullies, g, 0.5 * gullies.frequency) == 0.0);
        REQUIRE(erosion(3, gullies, g, 1e3) == erosion(3, gullies, g));
    }
}
