#include <ws/world/relief.hpp>

#include <ws/dmath/vec3.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/model/operation_codec.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

using namespace ws::world;
using ws::testing::unwrap;
namespace model = ws::model;

namespace {

constexpr double radius = 10'000.0;
constexpr double relief = 800.0;

ws::tectonics::Simulation simulate() {
    ws::tectonics::Settings settings;
    settings.seed = 21;
    settings.cells = 2562;
    settings.plates = 8;
    settings.duration_myr = 80.0;
    auto sim = unwrap(ws::tectonics::Simulation::create(settings));
    sim.run();
    return sim;
}

} // namespace

TEST_CASE("sculpted relief rebuilds the simulated elevation", "[world][relief]") {
    const auto sim = simulate();
    const Relief r = tectonic_relief(sim, radius, relief);
    REQUIRE_FALSE(r.uplifts.empty());
    CHECK(r.fidelity > 0.97);
    const auto summary = sim.summary();
    CHECK(r.levels >= static_cast<std::size_t>((summary.highest_km - summary.lowest_km) / 0.5) - 1);

    std::size_t local = 0;
    for (const model::Uplift& u : r.uplifts) {
        REQUIRE(model::is_valid(u));
        // What an uplift raises lies within its cap, so the far side of the sphere is outside.
        if (u.loop->cap_angle() < 0.5 * std::numbers::pi) {
            REQUIRE(u.loop->nearest(u.loop->cap_centre() * -1.0).signed_angle > 0.0);
        }
        local += model::influence(u).is_everywhere() ? 0U : 1U;
    }
    CHECK(local > r.uplifts.size() * 9 / 10);

    std::vector<model::Operation> ops{
        model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = radius + r.base_height_m},
                       .combine = model::Combine::Add,
                       .material = 1}};
    ops.insert(ops.end(), r.uplifts.begin(), r.uplifts.end());

    // Ground height above each cell against the simulation's, in contour intervals.
    const double metres_per_km = relief / canonical_peak_km;
    const double interval_m = relief_interval_km * metres_per_km;
    const auto& grid = sim.grid();
    std::vector<double> offs;

    for (ws::geodesic::CellId c = 0; c < grid.cell_count(); c += 7) {
        const ws::dmath::Vec3 up = grid.centre(c);
        const model::FieldSample at = model::evaluate(ops, up * radius, 0.0);
        const double ground = -at.distance;
        const double expected = sim.elevation_km(c) * metres_per_km;
        const double off = std::abs(ground - expected) / interval_m;
        offs.push_back(off);
    }
    // Most ground is within half an interval, as the contours' easing intends; the rest is where
    // a lone cell stands above or below its neighbours, too small for the simulation to resolve,
    // and gets rounded off.
    std::ranges::sort(offs);
    CHECK(offs[offs.size() / 2] <= 0.35);
    CHECK(offs[offs.size() * 9 / 10] <= 1.25);
    CHECK(offs[offs.size() * 99 / 100] <= 3.5);
}

TEST_CASE("sculpted relief is deterministic", "[world][relief][determinism]") {
    const Relief r = tectonic_relief(simulate(), radius, relief);
    std::uint64_t h = 0xcbf29ce484222325ULL;
    const auto mix = [&h](std::uint64_t v) { h = (h ^ v) * 0x100000001b3ULL; };
    mix(std::bit_cast<std::uint64_t>(r.base_height_m));
    for (const model::Uplift& u : r.uplifts) {
        for (const std::byte b : unwrap(model::encode(u)).payload) {
            mix(std::to_integer<std::uint64_t>(b));
        }
    }
    INFO("hash " << h);
    CHECK(h == 0xe521adb44757781bULL);
}
