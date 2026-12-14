#include <ws/planet/fields.hpp>

#include <ws/tectonics/settings.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <limits>

using namespace ws::planet;
using ws::testing::unwrap;
namespace tectonics = ws::tectonics;

namespace {

tectonics::Settings small() {
    return tectonics::Settings{.seed = 7, .cells = 642, .plates = 6, .duration_myr = 20.0};
}

tectonics::Simulation finished() {
    tectonics::Simulation sim = unwrap(tectonics::Simulation::create(small()));
    sim.run();
    return sim;
}

} // namespace

TEST_CASE("fields mirror the finished simulation's world view", "[planet]") {
    const tectonics::Simulation sim = finished();
    const PlanetFields fields = unwrap(from_simulation(sim));
    CHECK(validate(fields));
    CHECK(fields.grid_frequency == sim.grid().frequency());
    CHECK(fields.cell_count() == sim.grid().cell_count());
    CHECK(fields.source == tectonics::fingerprint(sim.settings()));
    for (ws::geodesic::CellId c = 0; c < sim.grid().cell_count(); ++c) {
        REQUIRE(fields.elevation_km[c] == static_cast<float>(sim.elevation_km(c)));
        REQUIRE(fields.crust_thickness_km[c] == static_cast<float>(sim.crust(c).thickness_km));
        REQUIRE(fields.crust_age_myr[c] == static_cast<float>(sim.crust(c).age_myr));
        REQUIRE(fields.crust_type[c] == sim.crust(c).type);
        REQUIRE(fields.plate[c] == sim.owner(c));
    }
}

TEST_CASE("fields come only from a simulation that ran its duration", "[planet]") {
    tectonics::Simulation sim = unwrap(tectonics::Simulation::create(small()));
    CHECK(from_simulation(sim).error().code == ws::ErrorCode::InvalidArgument);
    sim.run();
    CHECK(from_simulation(sim));
    sim.step();
    CHECK(from_simulation(sim).error().code == ws::ErrorCode::InvalidArgument);
}

TEST_CASE("validation refuses impossible fields", "[planet]") {
    const PlanetFields good = unwrap(from_simulation(finished()));
    const auto refused = [](const PlanetFields& f) {
        const auto result = validate(f);
        return !result && result.error().code == ws::ErrorCode::InvalidArgument;
    };
    PlanetFields f = good;
    f.grid_frequency = 0;
    CHECK(refused(f));
    f = good;
    f.grid_frequency += 1;
    CHECK(refused(f));
    f = good;
    f.plate.pop_back();
    CHECK(refused(f));
    f = good;
    f.elevation_km[3] = std::numeric_limits<float>::quiet_NaN();
    CHECK(refused(f));
    f = good;
    f.crust_thickness_km[3] = 0.0F;
    CHECK(refused(f));
    f = good;
    f.crust_age_myr[3] = -1.0F;
    CHECK(refused(f));
    f = good;
    f.crust_type[3] = static_cast<tectonics::CrustType>(2);
    CHECK(refused(f));
}
