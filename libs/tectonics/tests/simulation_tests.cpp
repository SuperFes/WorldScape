#include <ws/tectonics/simulation.hpp>

#include <ws/dmath/math.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>

using namespace ws::tectonics;
using ws::geodesic::CellId;
using ws::testing::unwrap;

namespace {

Settings small() {
    return Settings{.seed = 42,
                    .cells = 2'562,
                    .plates = 8,
                    .continental_fraction = 0.3,
                    .duration_myr = 50.0,
                    .max_speed_deg_per_myr = 0.9};
}

std::uint64_t fingerprint(const Simulation& sim) {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    const auto add = [&](std::uint64_t v) { h = (h ^ v) * 0x100000001b3ULL; };
    for (CellId c = 0; c < sim.grid().cell_count(); ++c) {
        add(sim.owner(c));
        add(std::bit_cast<std::uint64_t>(sim.elevation_km(c)));
    }
    return h;
}

} // namespace

TEST_CASE("settings out of range are refused", "[tectonics]") {
    CHECK(validate(small()));
    Settings s = small();
    s.plates = 1;
    CHECK_FALSE(validate(s));
    s = small();
    s.cells = 5;
    CHECK_FALSE(validate(s));
    s = small();
    s.continental_fraction = 1.5;
    CHECK_FALSE(validate(s));
    s = small();
    s.duration_myr = -1.0;
    CHECK_FALSE(validate(s));
    s = small();
    s.max_speed_deg_per_myr = 0.0;
    CHECK_FALSE(validate(s));
    CHECK_FALSE(Simulation::create(s));
}

TEST_CASE("the initial planet is fully covered by plates", "[tectonics]") {
    const Simulation sim = unwrap(Simulation::create(small()));
    CHECK(sim.grid().cell_count() == 2'562);
    CHECK(sim.plate_count() >= 2);
    CHECK(sim.plate_count() <= 8);
    std::set<PlateId> seen;
    for (CellId c = 0; c < sim.grid().cell_count(); ++c) {
        REQUIRE(sim.owner(c) < sim.plate_count());
        seen.insert(sim.owner(c));
    }
    CHECK(seen.size() == sim.plate_count());
}

TEST_CASE("continents cover the requested share", "[tectonics]") {
    for (const double fraction : {0.0, 0.3, 0.6, 1.0}) {
        Settings s = small();
        s.continental_fraction = fraction;
        const Summary summary = unwrap(Simulation::create(s)).summary();
        INFO("fraction " << fraction << " got " << summary.continental_fraction);
        CHECK(std::fabs(summary.continental_fraction - fraction) < 0.01);
    }
}

TEST_CASE("initial relief is shallow ocean floor and low continents", "[tectonics]") {
    const Summary summary = unwrap(Simulation::create(small())).summary();
    CHECK(summary.lowest_km < -3.0);
    CHECK(summary.lowest_km > -6.5);
    CHECK(summary.highest_km > 0.5);
    CHECK(summary.highest_km < 3.0);
}

TEST_CASE("the time step keeps plates under half a cell per step", "[tectonics]") {
    const Simulation sim = unwrap(Simulation::create(small()));
    double fastest = 0.0;
    for (std::size_t p = 0; p < sim.plate_count(); ++p) {
        fastest = std::fmax(fastest, sim.motion(static_cast<PlateId>(p)).speed_rad_per_myr);
    }
    CHECK(fastest == 0.9 * ws::dmath::pi / 180.0);
    // About 1/sqrt(cells) radians between neighbours; the step covers at most half.
    const double spacing = std::sqrt(4.0 * ws::dmath::pi / 2'562.0);
    CHECK(fastest * sim.time_step_myr() < 0.5 * spacing);
    CHECK(fastest * sim.time_step_myr() > 0.25 * spacing);
}

TEST_CASE("creation is deterministic", "[tectonics][determinism]") {
    const Simulation a = unwrap(Simulation::create(small()));
    const Simulation b = unwrap(Simulation::create(small()));
    CHECK(fingerprint(a) == fingerprint(b));
    Settings other = small();
    other.seed = 43;
    CHECK(fingerprint(unwrap(Simulation::create(other))) != fingerprint(a));
    INFO("hash " << std::to_string(fingerprint(a)));
    CHECK(fingerprint(a) == 0x56b1bbd7d475f01eULL);
}
