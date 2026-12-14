#include <ws/world/chunk_source.hpp>

#include <ws/core/parallel.hpp>
#include <ws/model/operation_codec.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/temp_dir.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/history.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

using namespace ws::world;
using ws::testing::unwrap;
namespace model = ws::model;
namespace spatial = ws::spatial;
namespace terrain = ws::terrain;
namespace terrain_store = ws::terrain_store;

namespace {

constexpr double radius = 1000.0;

terrain_store::PlanetIdentity identity() {
    const auto frame = unwrap(spatial::OctreeFrame::for_planet(
        spatial::WorldPos{},
        spatial::PlanetExtent{.radius_m = radius, .headroom_m = 200.0, .leaf_size_m = 0.25}));
    return {.frame = frame, .seed = 1};
}

// The planet's history recorded into `s`.
void record_planet(terrain_store::TerrainStore& s) {
    REQUIRE(record(s,
                   model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = radius},
                                  .combine = model::Combine::Add,
                                  .material = 1},
                   1));
    REQUIRE(record(s,
                   model::Displace{.seed = 5,
                                   .amplitude = 20.0,
                                   .wavelength = 200.0,
                                   .octaves = 6,
                                   .reference_radius = radius},
                   1));
}

terrain_store::TerrainStore planet() {
    auto s = unwrap(terrain_store::TerrainStore::create_in_memory(identity()));
    record_planet(s);
    return s;
}

// Chunks at `depth` along the +x axis through the surface.
std::vector<spatial::CellKey> surface_chunks(const terrain_store::TerrainStore& s,
                                             std::uint8_t depth, int count) {
    std::vector<spatial::CellKey> keys;
    const double edge = spatial::units_to_metres(s.layout().frame().cell_edge(depth));
    for (int i = 0; i < count; ++i) {
        const model::Vec3 p{.x = radius - (0.5 * count * edge) + (i * edge), .y = 1.0, .z = 1.0};
        keys.push_back(
            unwrap(s.layout().chunk_at(unwrap(spatial::position_from_metres(p)), depth)));
    }
    return keys;
}

} // namespace

TEST_CASE("a chunk source gives the history's chunks, keeping the recent ones",
          "[world][chunk_source]") {
    auto s = planet();
    OperationCache cache;
    ChunkSource source(s, cache, 2);
    const auto keys = surface_chunks(s, 6, 3);
    for (const auto key : keys) {
        const auto chunk = unwrap(source.get(key));
        CHECK(chunk->key == key);
        CHECK(*chunk == unwrap(unwrap(s.get_chunk(key))));
    }
    CHECK(source.stats().loads == 3);
    // The last two are kept; the first was let go and is loaded again.
    REQUIRE(source.get(keys[2]));
    REQUIRE(source.get(keys[1]));
    CHECK(source.stats().loads == 3);
    REQUIRE(source.get(keys[0]));
    CHECK(source.stats().loads == 4);
}

TEST_CASE("threads asking for the same chunks share one load of each", "[world][chunk_source]") {
    auto s = planet();
    OperationCache cache;
    ChunkSource source(s, cache, 64);
    const auto keys = surface_chunks(s, 6, 4);
    std::mutex mutex;
    std::vector<std::shared_ptr<const terrain::Chunk>> seen(keys.size());
    // Many requests, each chunk asked for by several threads at once.
    const auto asked = ws::parallel_for(64, 8, "test", [&](std::size_t i) -> ws::Status {
        const std::size_t k = i % keys.size();
        auto chunk = source.get(keys[k]);
        if (!chunk) {
            return std::unexpected{chunk.error()};
        }
        const std::scoped_lock lock{mutex};
        if (!seen[k]) {
            seen[k] = *chunk;
        }
        // While kept, every request is handed the same chunk.
        return seen[k] == *chunk ? ws::Status{}
                                 : ws::Status{ws::make_error(ws::ErrorCode::Unknown, "copied")};
    });
    REQUIRE(asked);
    CHECK(source.stats().loads == keys.size());
    for (std::size_t k = 0; k < keys.size(); ++k) {
        CHECK(seen[k]->samples == unwrap(unwrap(s.get_chunk(keys[k]))).samples);
    }
}

TEST_CASE("threads reading a planet's file each read through their own connection",
          "[world][chunk_source]") {
    const ws::testing::TempDir dir{"chunk_source_file"};
    auto s =
        unwrap(terrain_store::TerrainStore::create(dir.path() / "planet.wsterrain", identity()));
    record_planet(s);
    OperationCache cache;
    ChunkSource source(s, cache, 64);
    const auto keys = surface_chunks(s, 6, 8);
    REQUIRE(ws::parallel_for(keys.size(), 4, "test", [&](std::size_t i) -> ws::Status {
        auto chunk = source.get(keys[i]);
        if (!chunk) {
            return std::unexpected{chunk.error()};
        }
        return {};
    }));
    // The same chunks as a planet in memory, materialized one by one through its one connection.
    auto memory = planet();
    OperationCache memory_cache;
    for (const auto key : keys) {
        CHECK(unwrap(materialize(memory, memory_cache, key)).samples ==
              unwrap(unwrap(s.get_chunk(key))).samples);
    }
    CHECK(source.stats().loads == keys.size());
}

TEST_CASE("a chunk that fails to load is reported and can be asked for again",
          "[world][chunk_source]") {
    auto s = planet();
    REQUIRE(s.append_edit(terrain_store::EditRequest{
        .author = 1,
        .kind = static_cast<std::uint16_t>(model::OperationKind::Boolean),
        .bounds = s.planet().frame.root_box(),
        .payload = {std::byte{model::operation_format_version}, std::byte{0}}}));
    OperationCache cache;
    ChunkSource source(s, cache, 4);
    const auto key = surface_chunks(s, 6, 1).front();
    CHECK(source.get(key).error().code == ws::ErrorCode::Parse);
    CHECK(source.get(key).error().code == ws::ErrorCode::Parse);
    CHECK(source.stats().loads == 0);
}
