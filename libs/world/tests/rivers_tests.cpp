#include <ws/world/rivers.hpp>

#include <ws/dmath/math.hpp>
#include <ws/model/ground.hpp>
#include <ws/model/shape.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/relief.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <memory>
#include <numbers>
#include <utility>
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
    // The island sculpted from its heights.
    std::vector<model::Operation> ground;
};

// A knoll `angle` radians across about `top`, as an uplift raising the ground `height` metres.
model::Uplift knoll(const ws::dmath::Vec3& top, double angle, double height) {
    const ws::dmath::Vec3 east = ws::dmath::normalized(ws::dmath::cross({.z = 1.0}, top));
    const ws::dmath::Vec3 north = ws::dmath::cross(top, east);
    std::vector<model::SurfaceLoop::Vertex> ring;
    constexpr int sides = 12;
    for (int i = 0; i < sides; ++i) {
        const double around = 2.0 * std::numbers::pi * i / sides;
        ring.push_back(
            {.direction = ws::dmath::normalized(
                 (top * std::cos(angle)) +
                 (((east * std::cos(around)) + (north * std::sin(around))) * std::sin(angle))),
             .width = 10.0});
    }
    return model::Uplift{.loop = std::make_shared<const model::SurfaceLoop>(
                             unwrap(model::SurfaceLoop::create(std::move(ring)))),
                         .height = height,
                         .reference_radius = radius,
                         .band = 1000.0};
}

// A round island rising to 3 km, its flanks gentle near the shore and steep near the top, the
// ground the rivers cut into dotted with knolls too small for its cells to show.
Island island() {
    Island i{.grid = unwrap(Grid::create(Grid::frequency_for_cells(10242))),
             .height_km = {},
             .runoff_mm = {},
             .ground = {}};
    const ws::dmath::Vec3 top{.z = 1.0};
    for (CellId c = 0; c < i.grid.cell_count(); ++c) {
        const double up = ws::dmath::dot(i.grid.centre(c), top);
        const double t = (up - 0.6) / 0.4;
        i.height_km.push_back(t < 0.0 ? (6.0 * t) - 0.2 : 3.0 * t * t * t);
        i.runoff_mm.push_back(900.0);
    }
    const Relief relief =
        sculpted_relief(i.grid, i.height_km, radius, metres_per_km * canonical_peak_km, 0.0);
    i.ground.emplace_back(model::ShapeOp{
        .shape = model::Sphere{.centre = {}, .radius = radius + relief.base_height_m},
        .combine = model::Combine::Add,
        .material = 1});
    i.ground.insert(i.ground.end(), relief.uplifts.begin(), relief.uplifts.end());
    constexpr int knolls = 400;
    for (int k = 0; k < knolls; ++k) {
        // Spread evenly over the island's top, from the pole down to its shore.
        const double up = 1.0 - (0.4 * (k + 0.5) / knolls);
        const double around = k * std::numbers::pi * (3.0 - std::sqrt(5.0));
        const double out = std::sqrt(1.0 - (up * up));
        i.ground.emplace_back(knoll(
            {.x = out * std::cos(around), .y = out * std::sin(around), .z = up}, 0.004, 40.0));
    }
    return i;
}

RiverPlanet planet() {
    return RiverPlanet{.radius_m = radius,
                       .sea_level_m = 0.0,
                       .metres_per_km = metres_per_km,
                       .detail = {{.amplitude_m = 10.0, .ramp = {}}},
                       .bed_material = 7,
                       .lake_material = 8,
                       .bed_depth_m = 2.0,
                       .band_m = 2000.0,
                       .leaf_size_m = 0.25,
                       .seed = 3};
}

RiverValleys carve(const Island& i) {
    return river_valleys(
        {.grid = &i.grid, .height_km = i.height_km, .runoff_mm = i.runoff_mm, .cut_into = i.ground},
        {.cells = i.grid.cell_count(), .min_discharge_m3s = 2000.0}, planet());
}

// Ground height above the radius under a direction, and the most detail could add.
double ground_at(const Island& i, const ws::dmath::Vec3& direction) {
    return i.height_km[i.grid.nearest(direction)] * metres_per_km;
}

// How far a direction lies from a valley's axis, and how far its floor reaches there, in metres.
std::pair<double, double> across_floor(const model::Valley& v, const ws::dmath::Vec3& direction) {
    std::size_t edge = 0;
    double nearest = 10.0;
    for (std::size_t e = 0; e < v.course->edge_count(); ++e) {
        const double a = v.course->edge_point(e, direction).angle;
        if (a < nearest) {
            nearest = a;
            edge = e;
        }
    }
    const double t = v.course->edge_point(edge, direction).along;
    const double floor = (*v.sections)[edge].floor +
                         (t * ((*v.sections)[edge + 1].floor - (*v.sections)[edge].floor));
    return {nearest * radius, floor};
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
        // The channel runs from the valley's source to its end along a bed no higher than the
        // floodplain, never uphill, cut a channel's depth and more into it, its walls climbing
        // past the 10 m detail could raise across it.
        const model::Valley& channel = r.channels[k];
        REQUIRE(model::is_valid(channel));
        const auto& cut = *channel.sections;
        const auto along = channel.course->vertices();
        CHECK(model::angle_between(along.front().direction, vertices.front().direction) < 1e-12);
        CHECK(model::angle_between(along.back().direction, vertices.back().direction) < 1e-12);
        CHECK(cut.back().bed_radius < sections.back().bed_radius);
        for (std::size_t j = 0; j < cut.size(); ++j) {
            if (j > 0) {
                REQUIRE(cut[j].bed_radius <= cut[j - 1].bed_radius);
            }
            REQUIRE(cut[j].rise > 10.0);
        }
    }
    REQUIRE(high > 0);
    REQUIRE(low > 0);
    CHECK(high_cut / static_cast<double>(high) > 4.0 * (low_cut / static_cast<double>(low)));
}

TEST_CASE("valley walls climb past the ground wherever the valleys end", "[world][rivers]") {
    const Island i = island();
    const RiverValleys r = carve(i);
    REQUIRE(!r.valleys.empty());
    std::vector<ws::dmath::Vec3> edges;
    std::vector<double> tops;
    for (const model::Valley& v : r.valleys) {
        const model::SurfacePath& course = *v.course;
        const auto vertices = course.vertices();
        const auto& sections = *v.sections;
        for (std::size_t e = 0; e < course.edge_count(); ++e) {
            const ws::dmath::Vec3 a = vertices[e].direction;
            const ws::dmath::Vec3 b = vertices[e + 1].direction;
            const ws::dmath::Vec3 normal = ws::dmath::normalized(ws::dmath::cross(a, b));
            for (const double t : {0.0, 0.25, 0.5, 0.75, 1.0}) {
                const ws::dmath::Vec3 on = ws::dmath::normalized((a * (1.0 - t)) + (b * t));
                const double angle = 0.999 * course.width_at(e, t) / radius;
                for (const double side : {-1.0, 1.0}) {
                    const ws::dmath::Vec3 q = ws::dmath::normalized(
                        (on * std::cos(angle)) + (normal * (side * std::sin(angle))));
                    const auto at = course.edge_point(e, q);
                    if (!(at.angle * radius < course.width_at(e, at.along))) {
                        continue;
                    }
                    const auto lerp = [&](double from, double to) {
                        return from + (at.along * (to - from));
                    };
                    edges.push_back(q);
                    tops.push_back(lerp(sections[e].bed_radius, sections[e + 1].bed_radius) +
                                   lerp(sections[e].rise, sections[e + 1].rise));
                }
            }
        }
    }
    REQUIRE(edges.size() > 100);
    const auto ground =
        model::ground_radii(i.ground, edges, {.lo = radius - 2000.0, .hi = radius + 2000.0}, 1.0);
    for (std::size_t n = 0; n < edges.size(); ++n) {
        REQUIRE(ground[n].has_value());
        CHECK(ground[n].value_or(radius) <= tops[n] + 0.5);
    }
}

TEST_CASE("channels meander within their floodplains", "[world][rivers]") {
    const Island i = island();
    const RiverValleys r = carve(i);
    for (std::size_t k = 0; k < r.valleys.size(); ++k) {
        const model::Valley& v = r.valleys[k];
        for (const auto& point : r.channels[k].course->vertices()) {
            const auto [off, floor] = across_floor(v, point.direction);
            REQUIRE(off <= floor);
        }
    }
}

TEST_CASE("rivers meander across gentle ground, and run straighter down steep", "[world][rivers]") {
    const Island i = island();
    const RiverValleys r = carve(i);
    // How much longer each channel runs than its valley, on the low ground near the shore and
    // the high ground of the island's steep top.
    const auto length = [](const model::SurfacePath& path, double below, double above,
                           const auto& height_at) {
        double total = 0.0;
        const auto v = path.vertices();
        for (std::size_t j = 1; j < v.size(); ++j) {
            const double h = height_at(v[j].direction);
            if (h >= above && h < below) {
                total += model::angle_between(v[j - 1].direction, v[j].direction);
            }
        }
        return total;
    };
    const auto height_at = [&](const ws::dmath::Vec3& d) { return ground_at(i, d); };
    double low_channel = 0.0;
    double low_valley = 0.0;
    double high_channel = 0.0;
    double high_valley = 0.0;
    for (std::size_t k = 0; k < r.valleys.size(); ++k) {
        const model::SurfacePath& valley = *r.valleys[k].course;
        const model::SurfacePath& channel = *r.channels[k].course;
        low_channel += length(channel, 0.3 * metres_per_km, 0.0, height_at);
        low_valley += length(valley, 0.3 * metres_per_km, 0.0, height_at);
        high_channel += length(channel, 1e9, 1.5 * metres_per_km, height_at);
        high_valley += length(valley, 1e9, 1.5 * metres_per_km, height_at);
    }
    REQUIRE(low_valley > 0.0);
    REQUIRE(high_valley > 0.0);
    const double low = low_channel / low_valley;
    const double high = high_channel / high_valley;
    CHECK(low > 1.05);
    CHECK(high < 1.1);
    CHECK(low > high);
}

TEST_CASE("rivers leave the bends they cut off as oxbows across their floodplains",
          "[world][rivers]") {
    const Island i = island();
    const RiverValleys r = carve(i);
    REQUIRE_FALSE(r.oxbows.empty());
    CHECK_FALSE(r.lakebeds.empty());
    CHECK(r.lakebeds.size() <= r.oxbows.size());
    CHECK(r.oxbow_vertices > r.oxbows.size());
    for (const model::Hollow& oxbow : r.oxbows) {
        REQUIRE(model::is_valid(oxbow));
        // Bowls along the old channels.
        for (const model::HollowSection& section : *oxbow.sections) {
            CHECK(section.depth > 0.0);
            CHECK(section.floor == 0.0);
        }
        // On the floor of a valley.
        for (const auto& point : oxbow.course->vertices()) {
            bool on_floor = false;
            for (const model::Valley& v : r.valleys) {
                const auto [off, floor] = across_floor(v, point.direction);
                on_floor = on_floor || off <= floor;
            }
            REQUIRE(on_floor);
        }
    }
    for (const model::SurfacePaint& lake : r.lakebeds) {
        CHECK(lake.material == 8);
        CHECK(model::is_valid(lake));
    }
}

TEST_CASE("branches join the channel of the river they flow into", "[world][rivers]") {
    const Island i = island();
    const RiverValleys r = carve(i);
    std::size_t joining = 0;
    for (std::size_t k = 1; k < r.channels.size(); ++k) {
        const ws::dmath::Vec3 mouth = r.channels[k].course->vertices().back().direction;
        if (ground_at(i, mouth) < 0.0) {
            continue;
        }
        ++joining;
        double nearest = 10.0;
        for (std::size_t j = 0; j < k; ++j) {
            nearest = std::min(nearest, r.channels[j].course->angle_to(mouth));
        }
        CHECK(nearest * radius < 1e-6);
    }
    CHECK(joining > 0);
}

TEST_CASE("river valleys are deterministic", "[world][rivers][determinism]") {
    const Island i = island();
    const RiverValleys a = carve(i);
    const RiverValleys b = carve(i);
    CHECK(a.valleys == b.valleys);
    CHECK(a.channels == b.channels);
    CHECK(a.beds == b.beds);
    CHECK(a.oxbows == b.oxbows);
    CHECK(a.lakebeds == b.lakebeds);
}
