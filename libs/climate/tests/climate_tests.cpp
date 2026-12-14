#include <ws/climate/climate.hpp>

#include <ws/dmath/math.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <functional>
#include <numbers>
#include <vector>

using namespace ws::climate;
using Catch::Approx;
using ws::dmath::Vec3;
using ws::geodesic::CellId;
using ws::geodesic::Grid;
using ws::testing::unwrap;

namespace {

constexpr double degrees = 180.0 / std::numbers::pi;

double latitude(const Vec3& p) {
    return ws::dmath::asin(p.z) * degrees;
}

double longitude(const Vec3& p) {
    return ws::dmath::atan2(p.y, p.x) * degrees;
}

std::vector<double> heights(const Grid& grid, const std::function<double(const Vec3&)>& f) {
    std::vector<double> out(grid.cell_count());
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        out[c] = f(grid.centre(c));
    }
    return out;
}

// Mean of a climate value over cells passing a test.
double mean_over(const Grid& grid, const std::vector<Climate>& climate,
                 const std::function<bool(const Vec3&)>& where,
                 const std::function<double(const Climate&)>& value) {
    double sum = 0.0;
    int count = 0;
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        if (where(grid.centre(c))) {
            sum += value(climate[c]);
            ++count;
        }
    }
    REQUIRE(count > 0);
    return sum / count;
}

const Grid& grid() {
    static const Grid g = unwrap(Grid::create(Grid::frequency_for_cells(10'242)));
    return g;
}

double ocean(const Vec3& /*direction*/) {
    return -3.0;
}

// Land across the westerlies from 0 to 80 degrees east, with a ridge 3 km high from 20 to 26
// degrees when `ridge` is set.
std::function<double(const Vec3&)> westerly_continent(bool ridge) {
    return [ridge](const Vec3& p) {
        const double lat = latitude(p);
        const double lon = longitude(p);
        if (lat < 30.0 || lat > 60.0 || lon < 0.0 || lon > 80.0) {
            return -3.0;
        }
        return ridge && lon >= 20.0 && lon <= 26.0 ? 3.0 : 0.2;
    };
}

bool band(const Vec3& p, double lon_lo, double lon_hi) {
    const double lat = latitude(p);
    const double lon = longitude(p);
    return lat > 38.0 && lat < 52.0 && lon >= lon_lo && lon <= lon_hi;
}

} // namespace

TEST_CASE("sunlight follows latitude and season", "[climate]") {
    constexpr double tilt = 23.44 / degrees;
    CHECK(insolation(0.0, 0.0) == Approx(1361.0 / std::numbers::pi));
    CHECK(insolation(1.0, 0.0) == Approx(0.0).margin(1e-9));
    // Polar night, and a polar summer day brighter than the equator's.
    CHECK(insolation(1.0, -tilt) == 0.0);
    CHECK(insolation(1.0, tilt) > insolation(0.0, tilt));
    CHECK(insolation(ws::dmath::sin(45.0 / degrees), tilt) >
          insolation(ws::dmath::sin(45.0 / degrees), -tilt));
}

TEST_CASE("winds blow in belts set by rotation", "[climate]") {
    const auto at = [](double lat_deg) {
        const double lat = lat_deg / degrees;
        return Vec3{.x = ws::dmath::cos(lat), .y = 0.0, .z = ws::dmath::sin(lat)};
    };
    const Vec3 east{.y = 1.0};
    const auto north = [&](double lat_deg) { return ws::dmath::cross(at(lat_deg), east); };
    const Settings earth;
    // Trade winds from the north-east, westerlies from the south-west, polar easterlies.
    CHECK(ws::dmath::dot(wind(earth, at(15.0)), east) < 0.0);
    CHECK(ws::dmath::dot(wind(earth, at(15.0)), north(15.0)) < 0.0);
    CHECK(ws::dmath::dot(wind(earth, at(45.0)), east) > 0.0);
    CHECK(ws::dmath::dot(wind(earth, at(45.0)), north(45.0)) > 0.0);
    CHECK(ws::dmath::dot(wind(earth, at(75.0)), east) < 0.0);
    // Mirrored south of the equator.
    CHECK(ws::dmath::dot(wind(earth, at(-15.0)), north(-15.0)) > 0.0);
    // Turning the other way reverses them; turning slowly leaves one cell, easterly throughout.
    Settings backwards;
    backwards.retrograde = true;
    CHECK(ws::dmath::dot(wind(backwards, at(45.0)), east) < 0.0);
    Settings slow;
    slow.rotation_period_h = 2'000.0;
    CHECK(circulation_cells(slow) == 1);
    CHECK(circulation_cells(earth) == 3);
    CHECK(ws::dmath::dot(wind(slow, at(45.0)), east) < 0.0);
    // Along the surface everywhere, poles included.
    for (const double lat : {-90.0, -40.0, 0.0, 30.0, 89.9, 90.0}) {
        CHECK(std::abs(ws::dmath::dot(wind(earth, at(lat)), at(lat))) < 1e-12);
        CHECK(ws::dmath::length(wind(earth, at(lat))) == Approx(1.0));
    }
}

TEST_CASE("an ocean world is hot at the equator and frozen at the poles", "[climate]") {
    const auto climate = simulate(grid(), heights(grid(), ocean), Settings{});
    const auto mean = [](const Climate& c) { return c.mean_c; };
    const double equator =
        mean_over(grid(), climate, [](const Vec3& p) { return std::abs(latitude(p)) < 5.0; }, mean);
    const double poles = mean_over(
        grid(), climate, [](const Vec3& p) { return std::abs(latitude(p)) > 80.0; }, mean);
    CHECK(equator > 24.0);
    CHECK(equator < 31.0);
    CHECK(poles < -5.0);
    // Without tilt there are no seasons.
    Settings upright;
    upright.axial_tilt_deg = 0.0;
    for (const Climate& c : simulate(grid(), heights(grid(), ocean), upright)) {
        REQUIRE(c.warmest_c == Approx(c.coldest_c));
    }
}

TEST_CASE("high ground is colder by the lapse rate", "[climate]") {
    const auto low = simulate(grid(), heights(grid(), [](const Vec3&) { return 0.5; }), Settings{});
    const auto high =
        simulate(grid(), heights(grid(), [](const Vec3&) { return 2.5; }), Settings{});
    for (CellId c = 0; c < grid().cell_count(); c += 97) {
        CHECK(low[c].mean_c - high[c].mean_c == Approx(13.0));
    }
}

TEST_CASE("mountains cast a rain shadow downwind", "[climate]") {
    const auto ridged = simulate(grid(), heights(grid(), westerly_continent(true)), Settings{});
    const auto rain = [](const Climate& c) { return c.precipitation_mm; };
    const double windward =
        mean_over(grid(), ridged, [](const Vec3& p) { return band(p, 12.0, 19.0); }, rain);
    const double leeward =
        mean_over(grid(), ridged, [](const Vec3& p) { return band(p, 28.0, 36.0); }, rain);
    CHECK(windward > 1.5 * leeward);
    const auto flat = simulate(grid(), heights(grid(), westerly_continent(false)), Settings{});
    const double open =
        mean_over(grid(), flat, [](const Vec3& p) { return band(p, 28.0, 36.0); }, rain);
    CHECK(open > 1.3 * leeward);
}

TEST_CASE("air crossing hills climbs only once", "[climate]") {
    // The same continent, either a plateau or ridged every few degrees up to the same height.
    const auto continent = [](bool ridged) {
        return [ridged](const Vec3& p) {
            const double lat = latitude(p);
            const double lon = longitude(p);
            if (lat < 30.0 || lat > 60.0 || lon < 0.0 || lon > 80.0) {
                return -3.0;
            }
            const bool crest = static_cast<int>(lon / 4.0) % 2 == 0;
            return ridged && !crest ? 0.2 : 1.0;
        };
    };
    const auto rain = [](const Climate& c) { return c.precipitation_mm; };
    const auto interior = [](const Vec3& p) { return band(p, 50.0, 78.0); };
    const auto plateau = simulate(grid(), heights(grid(), continent(false)), Settings{});
    const auto ridged = simulate(grid(), heights(grid(), continent(true)), Settings{});
    CHECK(mean_over(grid(), ridged, interior, rain) >
          0.7 * mean_over(grid(), plateau, interior, rain));
}

TEST_CASE("inland is drier and has harsher seasons than the coast", "[climate]") {
    const auto climate = simulate(grid(), heights(grid(), westerly_continent(false)), Settings{});
    const auto rain = [](const Climate& c) { return c.precipitation_mm; };
    const auto swing = [](const Climate& c) { return c.warmest_c - c.coldest_c; };
    const auto coast = [](const Vec3& p) { return band(p, 2.0, 10.0); };
    const auto interior = [](const Vec3& p) { return band(p, 65.0, 78.0); };
    CHECK(mean_over(grid(), climate, coast, rain) >
          1.5 * mean_over(grid(), climate, interior, rain));
    CHECK(mean_over(grid(), climate, interior, swing) > mean_over(grid(), climate, coast, swing));
}

TEST_CASE("climate settings are checked", "[climate]") {
    CHECK(validate(Settings{}));
    Settings s;
    s.axial_tilt_deg = 95.0;
    CHECK_FALSE(validate(s));
    s = Settings{};
    s.rotation_period_h = 0.0;
    CHECK_FALSE(validate(s));
    s = Settings{};
    s.cells = 4;
    CHECK_FALSE(validate(s));
    s = Settings{};
    s.temperature_offset_c = std::numeric_limits<double>::quiet_NaN();
    CHECK_FALSE(validate(s));
}

TEST_CASE("climate is deterministic", "[climate][determinism]") {
    const Grid small = unwrap(Grid::create(8));
    const auto climate = simulate(small, heights(small, westerly_continent(true)), Settings{});
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (const Climate& c : climate) {
        for (const double v :
             {c.mean_c, c.warmest_c, c.coldest_c, c.fourth_warmest_c, c.precipitation_mm}) {
            h = (h ^ std::bit_cast<std::uint64_t>(v)) * 0x100000001b3ULL;
        }
    }
    INFO("hash " << h);
    CHECK(h == 0xb27867e57d0d1f5bULL);
}
