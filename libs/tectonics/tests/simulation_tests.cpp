#include <ws/tectonics/simulation.hpp>

#include <ws/dmath/math.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <vector>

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

std::uint64_t world_hash(const Simulation& sim) {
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
    s = small();
    s.rift_interval_myr = 0.5;
    CHECK_FALSE(validate(s));
}

TEST_CASE("every setting changes the fingerprint", "[tectonics][determinism]") {
    const std::uint64_t base = fingerprint(small());
    CHECK(fingerprint(small()) == base);
    std::vector<Settings> variants(7, small());
    variants[0].seed = 43;
    variants[1].cells = 10'242;
    variants[2].plates = 9;
    variants[3].continental_fraction = 0.31;
    variants[4].duration_myr = 51.0;
    variants[5].max_speed_deg_per_myr = 1.0;
    variants[6].rift_interval_myr = 61.0;
    std::set<std::uint64_t> seen{base};
    for (const Settings& s : variants) {
        seen.insert(fingerprint(s));
    }
    CHECK(seen.size() == variants.size() + 1);
    INFO("fingerprint " << std::to_string(base));
    CHECK(base == 0x7e55adfc0715e9fdULL);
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
    CHECK(world_hash(a) == world_hash(b));
    Settings other = small();
    other.seed = 43;
    CHECK(world_hash(unwrap(Simulation::create(other))) != world_hash(a));
    INFO("hash " << std::to_string(world_hash(a)));
    CHECK(world_hash(a) == 0xb34dc7ebecd2e466ULL);
}

TEST_CASE("stepping keeps the planet covered and moves the plates", "[tectonics]") {
    Simulation sim = unwrap(Simulation::create(small()));
    std::vector<PlateId> before;
    before.reserve(sim.grid().cell_count());
    for (CellId c = 0; c < sim.grid().cell_count(); ++c) {
        before.push_back(sim.owner(c));
    }
    for (int i = 0; i < 40; ++i) {
        sim.step();
    }
    CHECK(sim.steps_taken() == 40);
    CHECK(sim.time_myr() == Catch::Approx(40.0 * sim.time_step_myr()));
    std::size_t changed = 0;
    double youngest_ocean = 1e9;
    for (CellId c = 0; c < sim.grid().cell_count(); ++c) {
        REQUIRE(sim.owner(c) < sim.plate_count());
        const Crust& crust = sim.crust(c);
        REQUIRE(crust.thickness_km > 0.0);
        if (crust.type == CrustType::Oceanic) {
            youngest_ocean = std::fmin(youngest_ocean, crust.age_myr);
        }
        changed += sim.owner(c) != before[c] ? 1U : 0U;
    }
    // Plates moved several cells, so boundaries shifted; rifts made fresh ocean floor (the
    // initial floor is at least 5 Myr old).
    CHECK(changed > sim.grid().cell_count() / 50);
    CHECK(youngest_ocean < sim.time_step_myr() * 2.0);
    const Summary summary = sim.summary();
    CHECK(summary.continental_fraction > 0.2);
    CHECK(summary.continental_fraction < 0.35);
}

TEST_CASE("run reaches the configured duration", "[tectonics]") {
    Settings s = small();
    s.duration_myr = 10.0;
    Simulation sim = unwrap(Simulation::create(s));
    REQUIRE_FALSE(sim.finished());
    sim.run();
    CHECK(sim.finished());
    CHECK(sim.steps_taken() == sim.total_steps());
    CHECK(sim.time_myr() == Catch::Approx(10.0));
}

// Over hundreds of Myr arcs, erosion, collision and rifting have to balance: continents neither
// vanish nor take over, mountains rise and collapse caps them near Earth's, and the plates
// neither weld into one nor shatter.
TEST_CASE("a long run settles into an Earth-like planet", "[tectonics]") {
    for (const std::uint64_t seed : {1ULL, 2ULL, 3ULL}) {
        Settings s = small();
        s.seed = seed;
        s.plates = 12;
        s.duration_myr = 300.0;
        Simulation sim = unwrap(Simulation::create(s));
        sim.run();
        const Summary summary = sim.summary();
        double land = 0.0;
        for (CellId c = 0; c < sim.grid().cell_count(); ++c) {
            land += sim.elevation_km(c) > 0.0 ? sim.grid().area(c) : 0.0;
        }
        land /= 4.0 * ws::dmath::pi;
        INFO("seed " << seed << " continental " << summary.continental_fraction << " land " << land
                     << " relief " << summary.lowest_km << ".." << summary.highest_km << " plates "
                     << summary.plates);
        CHECK(summary.continental_fraction > 0.2);
        CHECK(summary.continental_fraction < 0.35);
        // Part of every continent is drowned margin.
        CHECK(land < summary.continental_fraction * 0.9);
        CHECK(land > summary.continental_fraction * 0.4);
        CHECK(summary.highest_km > 5.0);
        CHECK(summary.highest_km < 9.5);
        CHECK(summary.lowest_km > -6.5);
        CHECK(summary.plates >= 6);
        CHECK(summary.plates <= 24);
    }
}

// Gaps only borrow crust from next door where two plates' jagged outlines meet and slide; any
// wider opening gets crust of its own, so borrowed crust never smears across open ground.
TEST_CASE("seams stay a cell wide between two plates", "[tectonics]") {
    Settings s = small();
    s.duration_myr = 150.0;
    Simulation sim = unwrap(Simulation::create(s));
    sim.run();
    std::size_t seams = 0;
    for (CellId c = 0; c < sim.grid().cell_count(); ++c) {
        if (!sim.in_seam(c)) {
            continue;
        }
        ++seams;
        std::set<PlateId> beside;
        for (const CellId n : sim.grid().neighbours(c)) {
            if (!sim.in_seam(n)) {
                beside.insert(sim.owner(n));
            }
        }
        INFO("cell " << c);
        CHECK(beside.size() >= 2);
    }
    CHECK(seams < sim.grid().cell_count() / 20);
}

TEST_CASE("stepping is deterministic", "[tectonics][determinism]") {
    Simulation a = unwrap(Simulation::create(small()));
    Simulation b = unwrap(Simulation::create(small()));
    for (int i = 0; i < 25; ++i) {
        a.step();
        b.step();
    }
    CHECK(world_hash(a) == world_hash(b));
    INFO("hash " << std::to_string(world_hash(a)));
    CHECK(world_hash(a) == 0x97ea4964fd3c9c47ULL);
}
