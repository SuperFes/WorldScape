#include <ws/world/operation_cache.hpp>

#include <ws/model/operation_codec.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/history.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

using namespace ws::world;
using ws::testing::unwrap;
namespace model = ws::model;
namespace spatial = ws::spatial;
namespace terrain_store = ws::terrain_store;

namespace {

terrain_store::TerrainStore store() {
    const auto frame = unwrap(spatial::OctreeFrame::for_planet(
        spatial::WorldPos{},
        spatial::PlanetExtent{.radius_m = 1000.0, .headroom_m = 200.0, .leaf_size_m = 0.25}));
    return unwrap(terrain_store::TerrainStore::create_in_memory({.frame = frame, .seed = 1}));
}

model::Operation ball(double x, double size) {
    return model::ShapeOp{.shape = model::Sphere{.centre = {.x = x}, .radius = size},
                          .combine = model::Combine::Add,
                          .material = 1};
}

std::vector<terrain_store::EditHeader> everything(terrain_store::TerrainStore& s) {
    return unwrap(s.edit_headers_overlapping(s.planet().frame.root_box(), 0));
}

} // namespace

TEST_CASE("cached operations are the recorded ones, decoded once", "[world][operation_cache]") {
    auto s = store();
    const std::vector<model::Operation> recorded{ball(0, 10), ball(100, 20), ball(-300, 5)};
    for (const auto& op : recorded) {
        REQUIRE(record(s, op, 1));
    }
    OperationCache cache;
    const auto headers = everything(s);
    CHECK(unwrap(cache.operations(s, headers)) == recorded);
    CHECK(cache.stats().misses == 3);
    CHECK(cache.stats().hits == 0);

    // Asked again, in another order, they come from the cache in the order asked.
    const std::vector<terrain_store::EditHeader> reversed{headers.rbegin(), headers.rend()};
    CHECK(unwrap(cache.operations(s, reversed)) ==
          std::vector<model::Operation>{recorded.rbegin(), recorded.rend()});
    CHECK(cache.stats().misses == 3);
    CHECK(cache.stats().hits == 3);
    CHECK(cache.stats().entries == 3);
}

TEST_CASE("the cache keeps within its budget, newest first", "[world][operation_cache]") {
    auto s = store();
    for (int i = 0; i < 10; ++i) {
        REQUIRE(record(s, ball(10.0 * i, 1.0), 1));
    }
    const auto headers = everything(s);
    const auto bytes = unwrap(unwrap(s.get_edit(headers.front().sequence))).payload.size();
    OperationCache cache(3 * bytes);
    for (const auto& header : headers) {
        REQUIRE(cache.operations(s, std::vector{header}));
    }
    CHECK(cache.stats().entries == 3);
    CHECK(cache.stats().bytes <= 3 * bytes);
    // The last three are kept; the first was dropped and is read again.
    REQUIRE(cache.operations(s, std::vector{headers.back()}));
    CHECK(cache.stats().hits == 1);
    REQUIRE(cache.operations(s, std::vector{headers.front()}));
    CHECK(cache.stats().misses == 11);
}

TEST_CASE("an edit that does not decode is an error and is not kept", "[world][operation_cache]") {
    auto s = store();
    REQUIRE(s.append_edit(terrain_store::EditRequest{
        .author = 1,
        .kind = static_cast<std::uint16_t>(model::OperationKind::Boolean),
        .bounds = s.planet().frame.root_box(),
        .payload = {std::byte{model::operation_format_version}, std::byte{0}}}));
    OperationCache cache;
    CHECK(cache.operations(s, everything(s)).error().code == ws::ErrorCode::Parse);
    CHECK(cache.stats().entries == 0);
}
