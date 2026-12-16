#include <ws/world/generation.hpp>

#include "support/planets.hpp"

#include <ws/model/operation_codec.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/history.hpp>
#include <ws/world/relief.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <variant>
#include <vector>

using namespace ws::world;
using ws::testing::unwrap;
namespace model = ws::model;
namespace spatial = ws::spatial;
namespace terrain = ws::terrain;

namespace {

constexpr GenerationSettings small = test::small_planet();
// A 12.5 km planet's leaves, and its coarsest chunks' samples.
constexpr StoredDetail detail{.leaf_size_m = 0.25, .coarsest_spacing_m = 1024.0};

GenerationSettings sized(double radius_m, double relief_m) {
    return {.radius_m = radius_m,
            .relief_m = relief_m,
            .tectonics = test::quick_tectonics(),
            .climate = test::quick_climate(),
            .rivers = test::quick_rivers()};
}

ws::terrain_store::TerrainStore store(std::uint64_t seed = 9) {
    const auto frame = unwrap(spatial::OctreeFrame::for_planet(
        spatial::WorldPos{},
        spatial::PlanetExtent{.radius_m = 1000.0, .headroom_m = 200.0, .leaf_size_m = 0.25}));
    return unwrap(
        ws::terrain_store::TerrainStore::create_in_memory({.frame = frame, .seed = seed}));
}

std::uint64_t fingerprint(const std::vector<model::Operation>& ops) {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (const auto& op : ops) {
        const auto encoded = unwrap(model::encode(op));
        h = (h ^ static_cast<std::uint64_t>(encoded.kind)) * 0x100000001b3ULL;
        for (const std::byte b : encoded.payload) {
            h = (h ^ std::to_integer<std::uint64_t>(b)) * 0x100000001b3ULL;
        }
    }
    return h;
}

spatial::CellKey chunk_at(const ws::terrain_store::TerrainStore& s, double z, std::uint8_t depth) {
    return unwrap(s.layout().chunk_at(
        unwrap(spatial::position_from_metres({.x = 0.0, .y = 0.0, .z = z})), depth));
}

} // namespace

TEST_CASE("generation settings must describe a planet", "[world][generation]") {
    CHECK(validate(small));
    CHECK_FALSE(validate(sized(0.0, 1.0)));
    CHECK_FALSE(validate(sized(100.0, 0.0)));
    CHECK_FALSE(validate(sized(100.0, 100.0)));
    CHECK_FALSE(validate(sized(std::numeric_limits<double>::infinity(), 1.0)));
    auto flooded = sized(100.0, 10.0);
    flooded.sea_level_m = 25.0;
    CHECK_FALSE(validate(flooded));
    auto soil = sized(100.0, 10.0);
    soil.soil_depth_m = -1.0;
    CHECK_FALSE(validate(soil));
    auto tilted = sized(100.0, 10.0);
    tilted.climate.axial_tilt_deg = 120.0;
    CHECK_FALSE(validate(tilted));
}

TEST_CASE("a planet is bedrock sculpted by its tectonics, with detail down to the leaf, coated "
          "by biome",
          "[world][generation]") {
    const auto ops = unwrap(planet_operations(7, sized(12500.0, 1000.0), detail));
    REQUIRE(ops.size() > 10);
    const auto& sphere = std::get<model::ShapeOp>(ops.front());
    CHECK(sphere.combine == model::Combine::Add);
    CHECK(sphere.material == bedrock);
    // Ocean floor lies below the radius: the base sits between the deepest trench and it.
    const double base = std::get<model::Sphere>(sphere.shape).radius;
    CHECK(base < 12500.0);
    CHECK(base > 12500.0 - 1000.0);
    // Uplifts, the valleys rivers cut, three layers of detail, the rivers' channels, then the
    // coats.
    std::size_t i = 1;
    for (; std::holds_alternative<model::Uplift>(ops[i]); ++i) {
        const auto& uplift = std::get<model::Uplift>(ops[i]);
        CHECK(uplift.reference_radius == 12500.0);
        CHECK(std::abs(uplift.height) >= 1000.0 * finest_relief_interval_km / 8.0);
        CHECK(std::abs(uplift.height) <= 1000.0 * relief_interval_km / 8.0);
        CHECK(model::is_valid(ops[i]));
    }
    CHECK(i > 1);
    const std::size_t first_valley = i;
    for (; std::holds_alternative<model::Valley>(ops[i]); ++i) {
        CHECK(model::is_valid(ops[i]));
        CHECK(std::get<model::Valley>(ops[i]).reference_radius == 12500.0);
    }
    const std::size_t valleys = i - first_valley;
    CHECK(valleys > 0);
    for (const std::size_t layer : {i, i + 1, i + 2}) {
        CHECK(std::get<model::Displace>(ops[layer]).anchor == model::Anchor::Surface);
        CHECK(model::is_valid(ops[layer]));
    }
    // Hills roll; mountain crests are ridged, only on high ground.
    CHECK(std::get<model::Displace>(ops[i]).pattern == model::Pattern::Rolling);
    const auto& crests = std::get<model::Displace>(ops[i + 1]);
    CHECK(crests.pattern == model::Pattern::Ridged);
    CHECK(model::ramp_scale(crests.ramp, 0.0) == 0.0);
    CHECK(model::ramp_scale(crests.ramp, 1000.0) == 1.0);
    // The finest layer reaches down to the leaf size: 125 m halves eight times above 0.25 m.
    CHECK(std::get<model::Displace>(ops[i + 2]).octaves == 9);
    // Gullies wear the slopes, only above the coast, and like the finest layer reach the leaf.
    const auto& gullies = std::get<model::Erode>(ops[i + 3]);
    CHECK(model::is_valid(ops[i + 3]));
    CHECK(gullies.foot_height == 0.0);
    CHECK(model::ramp_scale(gullies.ramp, 0.0) == 0.0);
    CHECK(model::ramp_scale(gullies.ramp, 1000.0) == 1.0);
    CHECK(gullies.octaves > 1);
    // One channel along each valley, narrower than its floor and cut below it.
    for (std::size_t k = 0; k < valleys; ++k) {
        const auto& valley = std::get<model::Valley>(ops[first_valley + k]);
        const auto& channel = std::get<model::Valley>(ops[i + 4 + k]);
        CHECK(model::is_valid(channel));
        CHECK(channel.sections->front().floor < valley.sections->front().floor);
        CHECK(channel.sections->front().bed_radius < valley.sections->front().bed_radius);
    }
    // Then what is left of the bends the rivers cut off.
    std::size_t first_coat = i + 4 + valleys;
    std::size_t oxbows = 0;
    while (first_coat < ops.size() && std::holds_alternative<model::Hollow>(ops[first_coat])) {
        CHECK(model::is_valid(ops[first_coat]));
        ++oxbows;
        ++first_coat;
    }
    REQUIRE(first_coat < ops.size());
    // The first coat covers everything; the rest each paint one region of a biome; then the
    // rivers' beds, one along each valley, and the beds of the oxbows still holding water.
    CHECK(std::get<model::SurfacePaint>(ops[first_coat]).loop == nullptr);
    CHECK(std::get<model::SurfacePaint>(ops[first_coat]).course == nullptr);
    std::size_t beds = 0;
    std::size_t lakebeds = 0;
    for (std::size_t c = first_coat; c < ops.size(); ++c) {
        const auto& coat = std::get<model::SurfacePaint>(ops[c]);
        CHECK(coat.depth == 2.0);
        CHECK(describe_material(coat.material).has_value());
        CHECK(model::is_valid(ops[c]));
        if (coat.course == nullptr) {
            CHECK(beds == 0);
        } else if (coat.material == riverbed) {
            CHECK(lakebeds == 0);
            ++beds;
        } else {
            CHECK(coat.material == lakebed);
            ++lakebeds;
        }
    }
    CHECK(beds == valleys);
    CHECK(lakebeds <= oxbows);
    INFO("oxbows " << oxbows << ", lakebeds " << lakebeds);

    CHECK(fingerprint(ops) ==
          fingerprint(unwrap(planet_operations(7, sized(12500.0, 1000.0), detail))));
    CHECK(fingerprint(ops) !=
          fingerprint(unwrap(planet_operations(8, sized(12500.0, 1000.0), detail))));
    INFO("fingerprint " << fingerprint(ops));
    CHECK(fingerprint(ops) == 0x2c3b72bcd0160e46ULL);

    auto bad = sized(12500.0, 1000.0);
    bad.tectonics.plates = 1;
    CHECK(planet_operations(7, bad, detail).error().code == ws::ErrorCode::InvalidArgument);
    CHECK(planet_operations(7, sized(12500.0, 1000.0),
                            {.leaf_size_m = 0.25, .coarsest_spacing_m = 0.1})
              .error()
              .code == ws::ErrorCode::InvalidArgument);
}

TEST_CASE("generation records survive encoding and refuse damage", "[world][generation]") {
    const auto data = encode_generation(small);
    CHECK(unwrap(decode_generation(data)) == small);
    auto everything = small;
    everything.sea_level_m = -12.5;
    everything.soil_depth_m = 3.0;
    everything.climate.axial_tilt_deg = 31.0;
    everything.climate.rotation_period_h = 9.0;
    everything.climate.retrograde = true;
    everything.climate.temperature_offset_c = 2.5;
    everything.rivers = {.cells = 10242, .min_discharge_m3s = 321.5};
    CHECK(unwrap(decode_generation(encode_generation(everything))) == everything);

    auto cut = data;
    cut.pop_back();
    CHECK(decode_generation(cut).error().code == ws::ErrorCode::Parse);
    auto longer = data;
    longer.push_back(std::byte{0});
    CHECK(decode_generation(longer).error().code == ws::ErrorCode::Corrupt);
    auto newer = data;
    newer[1] = std::byte{static_cast<std::uint8_t>(generator_version + 1)};
    CHECK(decode_generation(newer).error().code == ws::ErrorCode::Unsupported);
    CHECK(decode_generation(encode_generation(sized(5.0, 9.0))).error().code ==
          ws::ErrorCode::Corrupt);
}

TEST_CASE("a planet is generated once into its store", "[world][generation]") {
    auto s = store();
    const Generated first = unwrap(generate(s, small));
    CHECK(first.created);
    CHECK(first.operations > 10);
    const auto latest = unwrap(s.latest_edit_sequence());
    CHECK(latest == first.operations);
    CHECK(unwrap(unwrap(s.get_edit(1))).author == generation_author);

    const Generated again = unwrap(generate(s, small));
    CHECK_FALSE(again.created);
    CHECK(unwrap(s.latest_edit_sequence()) == latest);

    CHECK(generate(s, sized(1000.0, 90.0)).error().code == ws::ErrorCode::InvalidArgument);
    auto other_plates = small;
    other_plates.tectonics.plates = 6;
    CHECK(generate(s, other_plates).error().code == ws::ErrorCode::InvalidArgument);
    auto other_climate = small;
    other_climate.climate.axial_tilt_deg = 40.0;
    CHECK(generate(s, other_climate).error().code == ws::ErrorCode::InvalidArgument);
    auto other_rivers = small;
    other_rivers.rivers.min_discharge_m3s = 900.0;
    CHECK(generate(s, other_rivers).error().code == ws::ErrorCode::InvalidArgument);
    CHECK(unwrap(s.latest_edit_sequence()) == latest);
}

TEST_CASE("generation refuses a history it did not start", "[world][generation]") {
    auto s = store();
    REQUIRE(record(s,
                   model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = 10.0},
                                  .combine = model::Combine::Add,
                                  .material = bedrock},
                   5));
    CHECK(generate(s, small).error().code == ws::ErrorCode::Corrupt);
}

TEST_CASE("the generated planet is solid inside and open above", "[world][generation]") {
    auto s = store();
    OperationCache cache;
    REQUIRE(generate(s, small));
    const std::uint8_t depth = s.layout().finest_depth();

    const terrain::Chunk deep = unwrap(materialize(s, cache, chunk_at(s, 500.0, depth)));
    REQUIRE(deep.samples.is_uniform());
    CHECK(deep.samples.uniform_value().material == bedrock);

    const terrain::Chunk sky = unwrap(materialize(s, cache, chunk_at(s, 1150.0, depth)));
    REQUIRE(sky.samples.is_uniform());
    CHECK(sky.samples.uniform_value().material == terrain::material_none);

    // Somewhere within the relief of the radius, the ground is cut by the surface.
    bool surface = false;
    for (int step = -10; step < 10 && !surface; ++step) {
        const double z = 1000.0 + (8.0 * step);
        surface = !unwrap(materialize(s, cache, chunk_at(s, z, depth))).samples.is_uniform();
    }
    CHECK(surface);
}
