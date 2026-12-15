#include <ws/world/rivers.hpp>

#include <ws/dmath/math.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <vector>

using namespace ws::world;
using ws::geodesic::CellId;
using ws::geodesic::Grid;
using ws::testing::unwrap;
namespace model = ws::model;

namespace {

constexpr double radius = 10'000.0;
// 1000 m of relief: 125 m for each canonical km.
constexpr double metres_per_km = 125.0;

struct Island {
    Grid grid;
    std::vector<double> height_km;
    std::vector<double> runoff_mm;
};

// A round island rising to 3 km, its flanks gentle near the shore and steep near the top.
Island island() {
    Island i{.grid = unwrap(Grid::create(Grid::frequency_for_cells(10242))),
             .height_km = {},
             .runoff_mm = {}};
    const ws::dmath::Vec3 top{.z = 1.0};
    for (CellId c = 0; c < i.grid.cell_count(); ++c) {
        const double up = ws::dmath::dot(i.grid.centre(c), top);
        const double t = (up - 0.6) / 0.4;
        i.height_km.push_back(t < 0.0 ? (6.0 * t) - 0.2 : 3.0 * t * t * t);
        i.runoff_mm.push_back(900.0);
    }
    return i;
}

RiverPlanet planet() {
    return RiverPlanet{.radius_m = radius,
                       .sea_level_m = 0.0,
                       .metres_per_km = metres_per_km,
                       .detail = {{.amplitude_m = 10.0, .ramp = {}}},
                       .bed_material = 7,
                       .bed_depth_m = 2.0,
                       .band_m = 2000.0,
                       .leaf_size_m = 0.25,
                       .seed = 3};
}

RiverValleys carve(const Island& i) {
    return river_valleys({.grid = &i.grid, .height_km = i.height_km, .runoff_mm = i.runoff_mm},
                         {.cells = i.grid.cell_count(), .min_discharge_m3s = 2000.0}, planet());
}

// Ground height above the radius under a direction, and the most detail could add.
double ground_at(const Island& i, const ws::dmath::Vec3& direction) {
    return i.height_km[i.grid.nearest(direction)] * metres_per_km;
}

} // namespace

TEST_CASE("river settings are checked", "[world][rivers]") {
    CHECK(validate(RiverSettings{}));
    CHECK_FALSE(validate(RiverSettings{.cells = 11, .min_discharge_m3s = 100.0}));
    CHECK_FALSE(validate(RiverSettings{.cells = 20'000'000, .min_discharge_m3s = 100.0}));
    CHECK_FALSE(validate(RiverSettings{.cells = 2562, .min_discharge_m3s = 0.0}));
}

TEST_CASE("rivers cut valleys falling to the sea, deepest through high ground", "[world][rivers]") {
    const Island i = island();
    const RiverValleys r = carve(i);
    REQUIRE(r.valleys.size() > 5);
    REQUIRE(r.beds.size() == r.valleys.size());
    REQUIRE(r.channels.size() == r.valleys.size());

    double high_cut = 0.0;
    double low_cut = 0.0;
    std::size_t high = 0;
    std::size_t low = 0;
    for (std::size_t k = 0; k < r.valleys.size(); ++k) {
        const model::Valley& v = r.valleys[k];
        REQUIRE(model::is_valid(v));
        REQUIRE(model::is_valid(r.beds[k]));
        REQUIRE(r.beds[k].material == 7);
        const auto vertices = v.course->vertices();
        const auto& sections = *v.sections;
        for (std::size_t j = 0; j < sections.size(); ++j) {
            // Downhill all the way, and walls reaching the sculpted ground beside them.
            if (j > 0) {
                REQUIRE(sections[j].bed_radius <= sections[j - 1].bed_radius);
            }
            const double bed = sections[j].bed_radius - radius;
            const double ground = ground_at(i, vertices[j].direction);
            REQUIRE(bed + sections[j].rise >= ground);
            REQUIRE(sections[j].floor < vertices[j].width);
            if (ground > 1.5 * metres_per_km) {
                high_cut += ground - bed;
                ++high;
            } else if (ground > 0.0 && ground < 0.3 * metres_per_km) {
                low_cut += ground - bed;
                ++low;
            }
        }
        // Rivers end in the sea or on another river, below where they rise, and never cut more
        // than a channel's depth below the sea, a few metres here, however deep the sea floor
        // off their mouths.
        REQUIRE(sections.back().bed_radius < sections.front().bed_radius);
        REQUIRE(sections.back().bed_radius - radius > -10.0);
        // The channel follows the same bed, as wide as the river, its walls climbing past the
        // 10 m detail could raise across it.
        const model::Valley& channel = r.channels[k];
        REQUIRE(model::is_valid(channel));
        const auto& cut = *channel.sections;
        REQUIRE(cut.size() == sections.size());
        for (std::size_t j = 0; j < cut.size(); ++j) {
            REQUIRE(cut[j].bed_radius == sections[j].bed_radius);
            REQUIRE(cut[j].floor < sections[j].floor);
            REQUIRE(cut[j].rise > 10.0);
            REQUIRE(channel.course->vertices()[j].direction == vertices[j].direction);
        }
    }
    REQUIRE(high > 0);
    REQUIRE(low > 0);
    CHECK(high_cut / static_cast<double>(high) > 4.0 * (low_cut / static_cast<double>(low)));
}

TEST_CASE("river valleys are deterministic", "[world][rivers][determinism]") {
    const Island i = island();
    const RiverValleys a = carve(i);
    const RiverValleys b = carve(i);
    CHECK(a.valleys == b.valleys);
    CHECK(a.channels == b.channels);
    CHECK(a.beds == b.beds);
}
