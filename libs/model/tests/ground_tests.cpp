#include <ws/model/ground.hpp>

#include "support/loops.hpp"

#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <optional>
#include <vector>

using namespace ws::model;
using Catch::Approx;
using ws::testing::unwrap;

namespace {

constexpr ws::terrain::MaterialId rock = 1;
constexpr double radius = 1000.0;

std::vector<Operation> world() {
    return {ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                    .combine = Combine::Add,
                    .material = rock},
            Uplift{.loop = test::ring({.z = 1.0}, 0.3, 9, 60.0),
                   .height = 40.0,
                   .reference_radius = radius,
                   .band = 100.0},
            Displace{.seed = 2,
                     .anchor = Anchor::Surface,
                     .pattern = Pattern::Rolling,
                     .amplitude = 15.0,
                     .wavelength = 200.0,
                     .octaves = 6,
                     .gain = 0.5,
                     .reference_radius = radius}};
}

std::vector<Vec3> scattered(int count, std::uint64_t seed) {
    ws::dmath::Rng rng{seed};
    std::vector<Vec3> out;
    out.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        out.push_back(
            ws::dmath::normalized(Vec3{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()}));
    }
    return out;
}

constexpr Interval range{.lo = radius - 100.0, .hi = radius + 100.0};

} // namespace

TEST_CASE("the ground of a sphere is its radius", "[model][ground]") {
    const std::vector<Operation> ops{world().front()};
    const auto directions = scattered(50, 1);
    for (const auto& r : ground_radii(ops, directions, range, 7.0)) {
        CHECK(unwrap(r) == Approx(radius).margin(1e-9));
    }
}

TEST_CASE("the ground is where the field turns solid", "[model][ground]") {
    const std::vector<Operation> ops = world();
    const auto directions = scattered(300, 2);
    constexpr double spacing = 5.0;
    const auto ground = ground_radii(ops, directions, range, spacing);
    for (std::size_t i = 0; i < directions.size(); ++i) {
        const double g = unwrap(ground[i]);
        const Vec3& d = directions[i];
        CHECK(evaluate(ops, d * g, spacing).distance <= 0.0);
        CHECK(evaluate(ops, d * (g + 1e-6), spacing).distance > 0.0);
        // Open all the way up from there, at the spacing it was found by.
        for (int step = 1; g + (step * spacing) <= range.hi; ++step) {
            REQUIRE(evaluate(ops, d * (g + (step * spacing)), spacing).distance > 0.0);
        }
    }
}

TEST_CASE("asking together gives what asking alone does", "[model][ground]") {
    const std::vector<Operation> ops = world();
    auto directions = scattered(200, 3);
    const auto together = ground_radii(ops, directions, range, 3.0);
    for (std::size_t i = 0; i < directions.size(); i += 17) {
        const auto alone = ground_radii(ops, std::span{&directions[i], 1}, range, 3.0);
        REQUIRE(alone[0] == together[i]);
    }
    // Order makes no difference either.
    std::ranges::reverse(directions);
    const auto reversed = ground_radii(ops, directions, range, 3.0);
    for (std::size_t i = 0; i < directions.size(); ++i) {
        REQUIRE(reversed[i] == together[directions.size() - 1 - i]);
    }
}

TEST_CASE("no ground where the range is all open or all solid", "[model][ground]") {
    const std::vector<Operation> ops = world();
    const std::vector<Vec3> up{Vec3{.z = 1.0}};
    CHECK_FALSE(ground_radii(ops, up, {.lo = radius + 200.0, .hi = radius + 300.0}, 5.0)[0]);
    CHECK_FALSE(ground_radii(ops, up, {.lo = radius - 300.0, .hi = radius - 200.0}, 5.0)[0]);
    CHECK(ground_radii(ops, std::vector<Vec3>{}, range, 5.0).empty());
}
