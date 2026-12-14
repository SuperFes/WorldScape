#include <ws/world/generation.hpp>

#include <ws/model/operation_codec.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/history.hpp>

#include <catch2/catch_test_macros.hpp>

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

constexpr GenerationSettings small{.radius_m = 1000.0, .relief_m = 80.0};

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
    CHECK_FALSE(validate({.radius_m = 0.0, .relief_m = 1.0}));
    CHECK_FALSE(validate({.radius_m = 100.0, .relief_m = 0.0}));
    CHECK_FALSE(validate({.radius_m = 100.0, .relief_m = 100.0}));
    CHECK_FALSE(validate({.radius_m = std::numeric_limits<double>::infinity(), .relief_m = 1.0}));
}

TEST_CASE("the base planet is a deterministic sphere with layered relief", "[world][generation]") {
    const auto ops = base_planet(7, {.radius_m = 12500.0, .relief_m = 1000.0}, 0.25);
    REQUIRE(ops.size() == 4);
    const auto& sphere = std::get<model::ShapeOp>(ops[0]);
    CHECK(sphere.combine == model::Combine::Add);
    CHECK(sphere.material == bedrock);
    CHECK(std::get<model::Sphere>(sphere.shape).radius == 12500.0);
    for (std::size_t i = 1; i < ops.size(); ++i) {
        const auto& layer = std::get<model::Displace>(ops[i]);
        CHECK(layer.anchor == model::Anchor::Surface);
        CHECK(layer.reference_radius == 12500.0);
        CHECK(model::is_valid(ops[i]));
    }
    // The finest layer reaches down to the leaf size: 125 m halves eight times above 0.25 m.
    CHECK(std::get<model::Displace>(ops[3]).octaves == 9);

    CHECK(fingerprint(ops) ==
          fingerprint(base_planet(7, {.radius_m = 12500.0, .relief_m = 1000.0}, 0.25)));
    CHECK(fingerprint(ops) !=
          fingerprint(base_planet(8, {.radius_m = 12500.0, .relief_m = 1000.0}, 0.25)));
    CHECK(fingerprint(ops) == 0x757ab0d002fc4dabULL);
}

TEST_CASE("generation records survive encoding and refuse damage", "[world][generation]") {
    const auto data = encode_generation(small);
    CHECK(unwrap(decode_generation(data)) == small);

    auto cut = data;
    cut.pop_back();
    CHECK(decode_generation(cut).error().code == ws::ErrorCode::Parse);
    auto longer = data;
    longer.push_back(std::byte{0});
    CHECK(decode_generation(longer).error().code == ws::ErrorCode::Corrupt);
    auto newer = data;
    newer[1] = std::byte{static_cast<std::uint8_t>(generator_version + 1)};
    CHECK(decode_generation(newer).error().code == ws::ErrorCode::Unsupported);
    CHECK(decode_generation(encode_generation({.radius_m = 5.0, .relief_m = 9.0})).error().code ==
          ws::ErrorCode::Corrupt);
}

TEST_CASE("a planet is generated once into its store", "[world][generation]") {
    auto s = store();
    const Generated first = unwrap(generate(s, small));
    CHECK(first.created);
    CHECK(first.operations == 4);
    CHECK(unwrap(s.latest_edit_sequence()) == 4);
    CHECK(unwrap(unwrap(s.get_edit(1))).author == generation_author);

    const Generated again = unwrap(generate(s, small));
    CHECK_FALSE(again.created);
    CHECK(unwrap(s.latest_edit_sequence()) == 4);

    CHECK(generate(s, {.radius_m = 1000.0, .relief_m = 90.0}).error().code ==
          ws::ErrorCode::InvalidArgument);
    CHECK(unwrap(s.latest_edit_sequence()) == 4);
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
    REQUIRE(generate(s, small));
    const std::uint8_t depth = s.layout().finest_depth();

    const terrain::Chunk deep = unwrap(materialize(s, chunk_at(s, 500.0, depth)));
    REQUIRE(deep.samples.is_uniform());
    CHECK(deep.samples.uniform_value().material == bedrock);

    const terrain::Chunk sky = unwrap(materialize(s, chunk_at(s, 1150.0, depth)));
    REQUIRE(sky.samples.is_uniform());
    CHECK(sky.samples.uniform_value().material == terrain::material_none);

    // Somewhere within the relief of the radius, the ground is cut by the surface.
    bool surface = false;
    for (int step = -10; step < 10 && !surface; ++step) {
        const double z = 1000.0 + (8.0 * step);
        surface = !unwrap(materialize(s, chunk_at(s, z, depth))).samples.is_uniform();
    }
    CHECK(surface);
}
