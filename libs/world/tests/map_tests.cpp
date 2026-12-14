#include <ws/world/map.hpp>

#include "support/planets.hpp"

#include <ws/spatial/octree_frame.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/generation.hpp>
#include <ws/world/history.hpp>
#include <ws/world/materials.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>

using namespace ws::world;
using ws::testing::unwrap;
namespace model = ws::model;
namespace spatial = ws::spatial;

namespace {

constexpr GenerationSettings small = test::small_planet();

ws::terrain_store::TerrainStore generated() {
    const auto frame = unwrap(spatial::OctreeFrame::for_planet(
        spatial::WorldPos{},
        spatial::PlanetExtent{.radius_m = 1000.0, .headroom_m = 200.0, .leaf_size_m = 0.25}));
    auto store =
        unwrap(ws::terrain_store::TerrainStore::create_in_memory({.frame = frame, .seed = 3}));
    REQUIRE(generate(store, small));
    return store;
}

MapSettings settings(std::uint32_t width) {
    return {.width = width, .radius_m = 1000.0, .relief_m = 80.0, .sea_level_m = 0.0};
}

} // namespace

TEST_CASE("maps need a size and a scale", "[world][map]") {
    auto store = generated();
    OperationCache cache;
    CHECK(render_map(store, cache, settings(0)).error().code == ws::ErrorCode::InvalidArgument);
    CHECK(render_map(store, cache, settings(31)).error().code == ws::ErrorCode::InvalidArgument);
    CHECK(
        render_map(store, cache, {.width = 32, .radius_m = 1000.0, .relief_m = 0.0}).error().code ==
        ws::ErrorCode::InvalidArgument);
}

TEST_CASE("a map finds the ground in every column", "[world][map]") {
    auto store = generated();
    OperationCache cache;
    const Map map = unwrap(render_map(store, cache, settings(64)));
    CHECK(map.image.width() == 64);
    CHECK(map.image.height() == 32);
    CHECK(map.open_columns == 0);
    CHECK(map.buried_columns == 0);
    CHECK(map.chunks > 0);
    // The layers together can move the ground by at most 1.54 times the relief; interpolation
    // between samples adds up to a sample spacing.
    const double spacing = 64.0;
    CHECK(map.lowest_m >= (-1.54 * 80.0) - spacing);
    CHECK(map.highest_m <= (1.54 * 80.0) + spacing);
    CHECK(map.lowest_m < map.highest_m);
    // Pixels are 98 m across the equator, so chunks are read at depth 1, with 64 m samples.
    CHECK(map.depth == 1);
    // The ground is coated by biome everywhere, and the coats differ.
    std::size_t columns = 0;
    for (const auto& [material, count] : map.ground_materials) {
        CHECK(describe_material(material).has_value());
        CHECK(material != bedrock);
        columns += count;
    }
    CHECK(columns == std::size_t{64} * 32);
    CHECK(map.ground_materials.size() > 1);
}

TEST_CASE("a map is the same however many threads trace it", "[world][map]") {
    // Each from a fresh planet, so the threads also share materializing its chunks.
    const auto traced = [](unsigned threads) {
        auto store = generated();
        OperationCache cache;
        MapSettings s = settings(64);
        s.threads = threads;
        return unwrap(render_map(store, cache, s));
    };
    const Map first = traced(1);
    const Map second = traced(5);
    CHECK(first.chunks == second.chunks);
    bool same = true;
    for (std::uint32_t y = 0; y < first.image.height(); ++y) {
        for (std::uint32_t x = 0; x < first.image.width(); ++x) {
            same = same && first.image.at(x, y) == second.image.at(x, y);
        }
    }
    CHECK(same);
    CHECK(first.ground_materials == second.ground_materials);
    CHECK(first.lowest_m == second.lowest_m);
    CHECK(first.highest_m == second.highest_m);
}

TEST_CASE("a map shows edits, not just what was generated", "[world][map]") {
    auto store = generated();
    OperationCache cache;
    const Map before = unwrap(render_map(store, cache, settings(64)));
    // A crater at latitude 0, longitude 0, which is the middle of the map.
    REQUIRE(record(store,
                   model::ShapeOp{.shape = model::Sphere{.centre = {.x = 1000.0}, .radius = 400.0},
                                  .combine = model::Combine::Subtract},
                   7));
    const Map after = unwrap(render_map(store, cache, settings(64)));
    CHECK(after.lowest_m < before.lowest_m - 100.0);
    CHECK(after.image.at(32, 16) != before.image.at(32, 16));
    CHECK(after.image.at(0, 0) == before.image.at(0, 0));
}
