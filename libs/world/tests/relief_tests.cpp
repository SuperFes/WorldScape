#include <ws/world/relief.hpp>

#include <ws/dmath/vec3.hpp>
#include <ws/geodesic/grid.hpp>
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
    const Relief r = tectonic_relief(sim, radius, relief, 0.0);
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

    // Ground height above each cell against the simulation's, in contour intervals; and whether
    // it lies within the heights of the cell and its neighbours, as it must when the outlines stay
    // within a cell of where the simulation puts them.
    const double metres_per_km = relief / canonical_peak_km;
    const double interval_m = relief_interval_km * metres_per_km;
    const auto& grid = sim.grid();
    std::vector<double> offs;
    std::size_t within = 0;
    for (ws::geodesic::CellId c = 0; c < grid.cell_count(); c += 7) {
        const ws::dmath::Vec3 up = grid.centre(c);
        const model::FieldSample at = model::evaluate(ops, up * radius, 0.0);
        const double ground = -at.distance;
        const double expected = sim.elevation_km(c) * metres_per_km;
        offs.push_back(std::abs(ground - expected) / interval_m);
        double low = sim.elevation_km(c);
        double high = low;
        for (const ws::geodesic::CellId n : grid.neighbours(c)) {
            low = std::min(low, sim.elevation_km(n));
            high = std::max(high, sim.elevation_km(n));
        }
        if (ground >= (low * metres_per_km) - interval_m &&
            ground <= (high * metres_per_km) + interval_m) {
            ++within;
        }
    }
    // Ground between two contours stands midway between them, so most is within about half an
    // interval; the rest lies where the simulation steps sharply between cells, which the
    // smoothed outlines round off within the cell's neighbourhood.
    std::ranges::sort(offs);
    INFO("median " << offs[offs.size() / 2] << ", within " << within << " of " << offs.size());
    CHECK(offs[offs.size() / 2] <= 0.6);
    CHECK(within >= offs.size() * 98 / 100);
}

TEST_CASE("sculpted relief follows gentle slopes without terracing", "[world][relief]") {
    // Ground rising evenly from 0.4 km below the sea to 0.2 km above it, as low land does.
    const auto grid =
        unwrap(ws::geodesic::Grid::create(ws::geodesic::Grid::frequency_for_cells(2562)));
    const ws::dmath::Vec3 axis =
        ws::dmath::normalized(ws::dmath::Vec3{.x = 0.3, .y = -0.2, .z = 1.0});
    std::vector<double> elevation(grid.cell_count());
    for (ws::geodesic::CellId c = 0; c < grid.cell_count(); ++c) {
        elevation[c] = (0.3 * ws::dmath::dot(grid.centre(c), axis)) - 0.1;
    }
    const Relief r = sculpted_relief(grid, elevation, radius, relief, 0.0);
    std::vector<model::Operation> ops{
        model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = radius + r.base_height_m},
                       .combine = model::Combine::Add,
                       .material = 1}};
    ops.insert(ops.end(), r.uplifts.begin(), r.uplifts.end());
    const double metres_per_km = relief / canonical_peak_km;
    // Off by how much, in the finest contour intervals.
    std::vector<double> offs;
    for (ws::geodesic::CellId c = 0; c < grid.cell_count(); c += 3) {
        const double ground = -model::evaluate(ops, grid.centre(c) * radius, 0.0).distance;
        offs.push_back(std::abs(ground - (elevation[c] * metres_per_km)) /
                       (finest_relief_interval_km * metres_per_km));
    }
    std::ranges::sort(offs);
    INFO("median " << offs[offs.size() / 2] << ", 90th " << offs[offs.size() * 9 / 10]);
    CHECK(offs[offs.size() / 2] <= 0.1);
    CHECK(offs[offs.size() * 9 / 10] <= 0.25);
}

TEST_CASE("sculpted ground keeps to the simulation's side of the sea", "[world][relief]") {
    const auto sim = simulate();
    const auto& grid = sim.grid();
    const double metres_per_km = relief / canonical_peak_km;
    // Whatever the sea's height, ground away from the coast is never left at sea level.
    for (const double sea_km : {0.0, 0.3, -0.2}) {
        const double sea_m = sea_km * metres_per_km;
        const Relief r = tectonic_relief(sim, radius, relief, sea_m);
        std::vector<model::Operation> ops{
            model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = radius + r.base_height_m},
                           .combine = model::Combine::Add,
                           .material = 1}};
        ops.insert(ops.end(), r.uplifts.begin(), r.uplifts.end());
        const double margin_m = 0.2 * relief_interval_km * metres_per_km;
        std::size_t inland = 0;
        std::size_t kept = 0;
        for (ws::geodesic::CellId c = 0; c < grid.cell_count(); c += 3) {
            const bool land = sim.elevation_km(c) >= sea_km;
            const auto neighbours = grid.neighbours(c);
            if (!std::ranges::all_of(neighbours, [&](ws::geodesic::CellId n) {
                    return (sim.elevation_km(n) >= sea_km) == land;
                })) {
                continue;
            }
            ++inland;
            const double ground =
                -model::evaluate(ops, grid.centre(c) * (radius + sea_m), 0.0).distance;
            if (land ? ground >= margin_m : ground <= -margin_m) {
                ++kept;
            }
        }
        INFO("sea " << sea_km << " km: " << kept << " of " << inland);
        CHECK(kept >= inland * 98 / 100);
    }
}

TEST_CASE("sculpted relief is deterministic", "[world][relief][determinism]") {
    const Relief r = tectonic_relief(simulate(), radius, relief, 0.0);
    std::uint64_t h = 0xcbf29ce484222325ULL;
    const auto mix = [&h](std::uint64_t v) { h = (h ^ v) * 0x100000001b3ULL; };
    mix(std::bit_cast<std::uint64_t>(r.base_height_m));
    for (const model::Uplift& u : r.uplifts) {
        for (const std::byte b : unwrap(model::encode(u)).payload) {
            mix(std::to_integer<std::uint64_t>(b));
        }
    }
    INFO("hash " << h);
    CHECK(h == 0x709c58dc276298fcULL);
}
