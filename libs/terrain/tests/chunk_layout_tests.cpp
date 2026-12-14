#include <ws/terrain/chunk_layout.hpp>

#include <ws/terrain/chunk.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

using ws::testing::unwrap;
namespace spatial = ws::spatial;

namespace {

// The first planet: 12.5 km radius, 3 km headroom, 0.25 m leaves.
spatial::OctreeFrame first_planet() {
    return unwrap(spatial::OctreeFrame::for_planet(
        {}, {.radius_m = 12'500.0, .headroom_m = 3'000.0, .leaf_size_m = 0.25}));
}

} // namespace

TEST_CASE("chunk layout puts full-resolution chunks one chunk above the leaves",
          "[terrain][layout]") {
    const auto layout = unwrap(ws::terrain::ChunkLayout::create(first_planet()));
    CHECK(layout.finest_depth() == 12);
    CHECK(layout.sample_spacing(12) == spatial::units_per_metre / 4);
    CHECK(layout.sample_spacing(11) == spatial::units_per_metre / 2);
    CHECK(layout.sample_spacing(0) == layout.frame().cell_edge(0) / ws::terrain::chunk_edge);
}

TEST_CASE("chunk layout refuses a frame too shallow for one chunk", "[terrain][layout]") {
    const auto frame = unwrap(spatial::OctreeFrame::create({}, 20, 4));
    auto layout = ws::terrain::ChunkLayout::create(frame);
    REQUIRE_FALSE(layout);
    CHECK(layout.error().code == ws::ErrorCode::InvalidArgument);
    CHECK(ws::terrain::ChunkLayout::create(unwrap(spatial::OctreeFrame::create({}, 20, 5))));
}

TEST_CASE("chunk layout places samples on the chunk's grid", "[terrain][layout]") {
    const auto layout = unwrap(ws::terrain::ChunkLayout::create(first_planet()));
    const auto p = unwrap(spatial::position_from_metres({.x = 1000.0, .y = -20.0, .z = 12'480.0}));
    const auto chunk = unwrap(layout.chunk_at(p, layout.finest_depth()));
    CHECK(layout.is_chunk(chunk));

    const auto box = layout.frame().bounds(chunk);
    CHECK(layout.sample_position(chunk, 0, 0, 0) == box.min);
    const auto far = layout.sample_position(chunk, 31, 31, 31);
    const auto spacing = layout.sample_spacing(chunk.depth());
    CHECK(far.x == box.max.x - spacing);
    CHECK(far.y == box.max.y - spacing);
    CHECK(far.z == box.max.z - spacing);
    CHECK(box.contains(far));
}

TEST_CASE("chunk layout has no chunks finer than its finest depth", "[terrain][layout]") {
    const auto layout = unwrap(ws::terrain::ChunkLayout::create(first_planet()));
    CHECK_FALSE(layout.chunk_at({}, layout.finest_depth() + 1));
    const auto leaf = unwrap(layout.frame().cell_at({}, layout.frame().leaf_depth()));
    CHECK_FALSE(layout.is_chunk(leaf));
    CHECK(layout.is_chunk(spatial::CellKey::root()));
}
