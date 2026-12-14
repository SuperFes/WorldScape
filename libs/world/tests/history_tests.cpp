#include <ws/world/history.hpp>

#include <ws/dmath/vec3.hpp>
#include <ws/model/chunk.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/model/operation_codec.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

using namespace ws::world;
using ws::testing::unwrap;
namespace model = ws::model;
namespace spatial = ws::spatial;
namespace terrain = ws::terrain;
using model::Vec3;

namespace {

constexpr terrain::MaterialId rock = 1;
constexpr terrain::MaterialId soil = 2;
constexpr double radius = 1000.0;
constexpr std::uint64_t generator = 1;
constexpr std::uint64_t player = 2;

ws::terrain_store::TerrainStore store() {
    const auto frame = unwrap(spatial::OctreeFrame::for_planet(
        spatial::WorldPos{},
        spatial::PlanetExtent{.radius_m = radius, .headroom_m = 200.0, .leaf_size_m = 0.25}));
    return unwrap(ws::terrain_store::TerrainStore::create_in_memory({.frame = frame, .seed = 1}));
}

model::Operation planet() {
    return model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = radius},
                          .combine = model::Combine::Add,
                          .material = rock};
}

model::Operation hills() {
    return model::Displace{.seed = 5,
                           .amplitude = 20.0,
                           .wavelength = 200.0,
                           .octaves = 6,
                           .reference_radius = radius};
}

model::Operation pit(const Vec3& at, double size, double blend = 0.0) {
    return model::ShapeOp{.shape = model::Sphere{.centre = at, .radius = size},
                          .combine = model::Combine::Subtract,
                          .blend = blend};
}

spatial::CellKey chunk_at(const ws::terrain_store::TerrainStore& s, const Vec3& p,
                          std::uint8_t depth) {
    return unwrap(s.layout().chunk_at(unwrap(spatial::position_from_metres(p)), depth));
}

const Vec3 top{.x = 0, .y = 0, .z = radius};

} // namespace

TEST_CASE("materialized chunks are the history's samples", "[world][history]") {
    auto s = store();
    OperationCache cache;
    std::vector<model::Operation> all{planet(), hills(), pit(top, 6.0, 2.0),
                                      pit(Vec3{.x = 0, .y = radius, .z = 0}, 30.0)};
    for (const auto& op : all) {
        REQUIRE(record(s, op, generator));
    }
    for (const std::uint8_t depth : {std::uint8_t{3}, s.layout().finest_depth()}) {
        const auto key = chunk_at(s, top, depth);
        const terrain::Chunk chunk = unwrap(materialize(s, cache, key));
        CHECK(chunk.key == key);
        CHECK(chunk.samples == unwrap(model::sample_chunk(s.layout(), key, all)));
        CHECK(unwrap(s.get_chunk(key)) == chunk);
    }
}

TEST_CASE("a current stored chunk is reused, a stale one resampled", "[world][history]") {
    auto s = store();
    OperationCache cache;
    REQUIRE(record(s, planet(), generator));
    const auto key = chunk_at(s, top, s.layout().finest_depth());
    const terrain::Chunk first = unwrap(materialize(s, cache, key));
    CHECK(first.stamp ==
          terrain::ChunkStamp{.generator = model::sampler_version, .edit_sequence = 1});

    // A copy stamped as current is taken as it is, which shows nothing was sampled again.
    terrain::Chunk marked = first;
    marked.samples = terrain::ChunkSamples::filled(
        terrain::Sample{.distance = 5, .material = terrain::material_none});
    REQUIRE(s.put_chunk(marked));
    CHECK(unwrap(materialize(s, cache, key)) == marked);

    // An operation on the far side of the planet does not reach the chunk.
    REQUIRE(record(s, pit(Vec3{.x = 0, .y = 0, .z = -radius}, 10.0), player));
    CHECK(unwrap(materialize(s, cache, key)) == marked);

    // One digging into it does.
    const auto dug = unwrap(record(s, pit(top, 3.0), player));
    const terrain::Chunk after = unwrap(materialize(s, cache, key));
    CHECK(after.stamp.edit_sequence == dug);
    CHECK(after.samples != marked.samples);
    CHECK(after.samples != first.samples);

    // A copy from another sampler is sampled again, though no operation is newer.
    terrain::Chunk older = after;
    older.stamp.generator = model::sampler_version + 1;
    older.samples = marked.samples;
    REQUIRE(s.put_chunk(older));
    CHECK(unwrap(materialize(s, cache, key)) == after);
}

TEST_CASE("the search widens for operations kept from farther away", "[world][history]") {
    auto s = store();
    OperationCache cache;
    REQUIRE(record(s, planet(), generator));
    const auto key = chunk_at(s, top, s.layout().finest_depth());
    const model::ChunkFrame frame = unwrap(model::chunk_frame(s.layout(), key));
    // Saturation at the finest depth is 32 m. The mound sits 60 m from the chunk, out of reach on
    // its own, but a widely blended cut recorded after it can move surfaces another 75 m.
    const Vec3 beside{.x = frame.samples.max.x + 60.0, .y = 0, .z = radius};
    const auto mound =
        unwrap(record(s,
                      model::ShapeOp{.shape = model::Sphere{.centre = beside, .radius = 4.0},
                                     .combine = model::Combine::Add,
                                     .material = soil},
                      generator));
    REQUIRE(record(s, pit(top + Vec3{.x = 0, .y = 0, .z = 40.0}, 5.0, 60.0), generator));

    const ChunkHistory history = unwrap(chunk_history(s, cache, key));
    CHECK(history.operations.size() == 3);
    CHECK(history.newest == mound + 1);
}

TEST_CASE("recording checks operations and bounds them to the planet", "[world][history]") {
    auto s = store();
    CHECK(record(s, model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = -1.0}}, 0)
              .error()
              .code == ws::ErrorCode::InvalidArgument);
    const auto everywhere = unwrap(record(s, hills(), generator));
    CHECK(unwrap(unwrap(s.get_edit(everywhere))).bounds == s.planet().frame.root_box());
    const auto small = unwrap(record(s, pit(top, 1.0), player));
    const auto edit = unwrap(unwrap(s.get_edit(small)));
    CHECK(edit.author == player);
    const auto at = unwrap(spatial::position_from_metres(top));
    CHECK(edit.bounds.min.x < at.x);
    CHECK(edit.bounds.max.z > at.z);
}

TEST_CASE("a damaged history is reported, not guessed around", "[world][history]") {
    auto s = store();
    OperationCache cache;
    REQUIRE(record(s, planet(), generator));
    REQUIRE(s.append_edit(ws::terrain_store::EditRequest{
        .author = player,
        .kind = static_cast<std::uint16_t>(model::OperationKind::Boolean),
        .bounds = s.planet().frame.root_box(),
        .payload = {std::byte{model::operation_format_version}, std::byte{0}}}));
    const auto key = chunk_at(s, top, s.layout().finest_depth());
    CHECK(materialize(s, cache, key).error().code == ws::ErrorCode::Parse);
}
