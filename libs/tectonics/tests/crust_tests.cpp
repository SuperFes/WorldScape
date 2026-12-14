#include <ws/tectonics/crust.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace ws::tectonics;
using Catch::Approx;

TEST_CASE("ocean floor deepens with age", "[tectonics][crust]") {
    const Crust ridge{.type = CrustType::Oceanic, .thickness_km = 7.0, .age_myr = 0.0};
    CHECK(elevation_km(ridge) == Approx(-2.5));
    const Crust old{.type = CrustType::Oceanic, .thickness_km = 7.0, .age_myr = 64.0};
    CHECK(elevation_km(old) == Approx(-2.5 - (0.35 * 8.0)));
    // Flattens beyond 100 Myr.
    const Crust ancient{.type = CrustType::Oceanic, .thickness_km = 7.0, .age_myr = 400.0};
    CHECK(elevation_km(ancient) == Approx(-6.0));
}

TEST_CASE("thicker crust floats higher", "[tectonics][crust]") {
    const Crust normal{.type = CrustType::Continental, .thickness_km = 35.0, .age_myr = 0.0};
    const Crust mountains{.type = CrustType::Continental, .thickness_km = 70.0, .age_myr = 0.0};
    const Crust shelf{.type = CrustType::Continental, .thickness_km = 31.0, .age_myr = 0.0};
    CHECK(elevation_km(shelf) == Approx(0.0).margin(1e-12));
    CHECK(elevation_km(normal) == Approx(4.0 * (0.55 / 3.3)));
    CHECK(elevation_km(mountains) == Approx(39.0 * (0.55 / 3.3)));
    const Crust arc{.type = CrustType::Oceanic, .thickness_km = 20.0, .age_myr = 0.0};
    CHECK(elevation_km(arc) > elevation_km(Crust{}));
}
