#include <ws/spatial/octree_frame.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <random>
#include <vector>

using namespace ws::spatial;
using ws::ErrorCode;
using ws::testing::unwrap;

namespace {

constexpr std::int64_t m = units_per_metre;

OctreeFrame planet(double radius, double headroom, double leaf, WorldPos centre = {}) {
    auto frame = OctreeFrame::for_planet(
        centre, PlanetExtent{.radius_m = radius, .headroom_m = headroom, .leaf_size_m = leaf});
    REQUIRE(frame);
    return *frame;
}

ErrorCode planet_error(double radius, double headroom, double leaf) {
    const auto frame = OctreeFrame::for_planet(
        WorldPos{}, PlanetExtent{.radius_m = radius, .headroom_m = headroom, .leaf_size_m = leaf});
    REQUIRE_FALSE(frame);
    return frame.error().code;
}

} // namespace

TEST_CASE("planet frames size the root to the planet", "[spatial][frame]") {
    // 15.5 km of reach needs a 2^15 m (32.768 km) root; 0.25 m leaves are 17 levels down.
    const OctreeFrame small = planet(12'500.0, 3'000.0, 0.25);
    CHECK(small.root_exponent() == 31);
    CHECK(small.leaf_depth() == 17);
    CHECK(small.cell_edge(0) == 32'768 * m);
    CHECK(small.cell_edge(17) == m / 4);
    CHECK(small.root_box() ==
          WorldBox{.min = WorldPos{.x = -16'384 * m, .y = -16'384 * m, .z = -16'384 * m},
                   .max = WorldPos{.x = 16'384 * m, .y = 16'384 * m, .z = 16'384 * m}});
    CHECK(small.describe() ==
          "octree root 32768 m centred at (0, 0, 0) m, leaf 0.25 m at depth 17");

    // Earth: 2^24 m root, the same leaf 26 levels down.
    const OctreeFrame earth = planet(6'371'000.0, 10'000.0, 0.25);
    CHECK(earth.root_exponent() == 40);
    CHECK(earth.leaf_depth() == 26);
}

TEST_CASE("the outermost point of the reach is inside the root", "[spatial][frame]") {
    // Reach exactly 2^14 m: the half-open root must grow to 2^16 m edge to include it.
    const OctreeFrame f = planet(16'384.0, 0.0, 1.0);
    CHECK(f.root_exponent() == 32);
    CHECK(f.cell_at(WorldPos{.x = 16'384 * m}, 0));
    CHECK(f.cell_at(WorldPos{.x = -16'384 * m}, 0));
}

TEST_CASE("invalid planet extents are refused", "[spatial][frame]") {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(planet_error(0.0, 0.0, 1.0) == ErrorCode::InvalidArgument);
    CHECK(planet_error(-1.0, 0.0, 1.0) == ErrorCode::InvalidArgument);
    CHECK(planet_error(nan, 0.0, 1.0) == ErrorCode::InvalidArgument);
    CHECK(planet_error(100.0, -1.0, 1.0) == ErrorCode::InvalidArgument);
    CHECK(planet_error(100.0, 0.0, 0.0) == ErrorCode::InvalidArgument);
    CHECK(planet_error(100.0, 0.0, 0.3) == ErrorCode::InvalidArgument);
    CHECK(planet_error(100.0, 0.0, 0x1p-17) == ErrorCode::InvalidArgument);
    CHECK(planet_error(100.0, 0.0, 1024.0) == ErrorCode::InvalidArgument);
    // 100,000 km at 2^-16 m leaves would need 44 levels.
    CHECK(planet_error(1e8, 0.0, 0x1p-16) == ErrorCode::OutOfRange);
    CHECK(planet(1e8, 0.0, 0x1p-14).leaf_depth() == 42);
    CHECK(planet_error(1e15, 0.0, 1.0) == ErrorCode::OutOfRange);
}

TEST_CASE("frames refuse roots that leave the coordinate range", "[spatial][frame]") {
    CHECK(OctreeFrame::create(WorldPos{}, 0, 0).error().code == ErrorCode::OutOfRange);
    CHECK(OctreeFrame::create(WorldPos{}, 63, 0).error().code == ErrorCode::OutOfRange);
    CHECK(OctreeFrame::create(WorldPos{}, 10, 11).error().code == ErrorCode::OutOfRange);
    CHECK(OctreeFrame::create(WorldPos{}, 50, 43).error().code == ErrorCode::OutOfRange);
    CHECK(OctreeFrame::create(WorldPos{}, 62, 42));
    const WorldPos edge{.x = std::numeric_limits<std::int64_t>::max() - 100};
    CHECK(OctreeFrame::create(edge, 7, 0));
    CHECK(OctreeFrame::create(edge, 8, 0).error().code == ErrorCode::Overflow);
}

TEST_CASE("cell bounds tile the parent exactly", "[spatial][frame]") {
    const OctreeFrame f = planet(12'500.0, 3'000.0, 0.25, WorldPos{.x = 7 * m, .y = -3, .z = 0});
    CHECK(f.bounds(CellKey::root()) == f.root_box());

    const CellKey parent = unwrap(f.cell_at(WorldPos{.x = 1'000 * m, .y = 2 * m, .z = -5 * m}, 9));
    const WorldBox pb = f.bounds(parent);
    std::int64_t volume_ratio = 0;
    for (std::uint8_t o = 0; o < 8; ++o) {
        const CellKey child = unwrap(parent.child(o));
        const WorldBox cb = f.bounds(child);
        CHECK(cb.max.x - cb.min.x == f.cell_edge(10));
        CHECK(pb.contains(cb.min));
        // The corner shared with the parent decides which half each axis is in.
        CHECK(cb.min.x == ((o & 1U) != 0 ? pb.min.x + f.cell_edge(10) : pb.min.x));
        CHECK(cb.min.y == ((o & 2U) != 0 ? pb.min.y + f.cell_edge(10) : pb.min.y));
        CHECK(cb.min.z == ((o & 4U) != 0 ? pb.min.z + f.cell_edge(10) : pb.min.z));
        ++volume_ratio;
    }
    CHECK(volume_ratio == 8);
}

TEST_CASE("point lookup agrees with bounds at every depth", "[spatial][frame]") {
    const OctreeFrame f = planet(12'500.0, 3'000.0, 0.25, WorldPos{.x = -11, .y = 5 * m, .z = 1});
    const WorldBox root = f.root_box();
    std::mt19937_64 rng{1234U};
    const auto pick = [&](std::int64_t lo, std::int64_t hi) {
        return lo + static_cast<std::int64_t>(rng() % static_cast<std::uint64_t>(hi - lo));
    };
    for (int i = 0; i < 2'000; ++i) {
        const WorldPos p{.x = pick(root.min.x, root.max.x),
                         .y = pick(root.min.y, root.max.y),
                         .z = pick(root.min.z, root.max.z)};
        const CellKey leaf = unwrap(f.cell_at(p, f.leaf_depth()));
        for (std::uint8_t d = 0; d <= f.leaf_depth(); ++d) {
            const CellKey cell = unwrap(f.cell_at(p, d));
            REQUIRE(f.bounds(cell).contains(p));
            REQUIRE(leaf.ancestor(d) == cell);
        }
    }
}

TEST_CASE("points outside the root have no cell", "[spatial][frame]") {
    const OctreeFrame f = planet(100.0, 0.0, 1.0);
    const WorldBox root = f.root_box();
    CHECK(f.cell_at(root.min, f.leaf_depth()));
    CHECK_FALSE(f.cell_at(root.max, f.leaf_depth()));
    CHECK_FALSE(f.cell_at(WorldPos{.x = root.min.x - 1}, 0));
    CHECK_FALSE(f.cell_at(WorldPos{.y = std::numeric_limits<std::int64_t>::min()}, 0));
    CHECK_FALSE(f.cell_at(WorldPos{.z = std::numeric_limits<std::int64_t>::max()}, 3));
    // The centre belongs to the upper octant on every axis.
    CHECK(unwrap(f.cell_at(WorldPos{}, 1)).octant() == octant_of(true, true, true));
}

TEST_CASE("frames accept only keys down to their leaf depth", "[spatial][frame]") {
    const OctreeFrame f = planet(100.0, 0.0, 1.0);
    const CellKey leaf = unwrap(f.cell_at(WorldPos{}, f.leaf_depth()));
    CHECK(f.accepts(leaf));
    CHECK_FALSE(f.accepts(unwrap(leaf.child(0))));
}

TEST_CASE("box overlap lists the cells a box touches", "[spatial][frame]") {
    // A small frame: root edge 2^10 units centred on the origin, 8 levels.
    const auto frame = unwrap(OctreeFrame::create({}, 10, 8));
    const std::int64_t edge = frame.cell_edge(3); // 128 units; root spans [-512, 512)

    SECTION("inside one cell") {
        const WorldBox box{.min = {.x = 1, .y = 1, .z = 1}, .max = {.x = 2, .y = 2, .z = 2}};
        const auto span = unwrap(frame.overlapping(box, 3));
        CHECK(span == CellSpan{.depth = 3, .x0 = 4, .x1 = 4, .y0 = 4, .y1 = 4, .z0 = 4, .z1 = 4});
        CHECK(span.widest() == 1);
        CHECK(span.keys() == std::vector{unwrap(frame.cell_at({.x = 1, .y = 1, .z = 1}, 3))});
    }
    SECTION("half-open max does not reach the next cell") {
        const WorldBox box{.min = {.x = 0, .y = 0, .z = 0},
                           .max = {.x = edge, .y = edge, .z = edge}};
        CHECK(unwrap(frame.overlapping(box, 3)).widest() == 1);
        const WorldBox one_more{.min = {}, .max = {.x = edge + 1, .y = edge, .z = edge}};
        const auto span = unwrap(frame.overlapping(one_more, 3));
        CHECK(span.x1 == span.x0 + 1);
        CHECK(span.keys().size() == 2);
    }
    SECTION("keys come out in key order and match each cell's bounds") {
        const WorldBox box{.min = {.x = -200, .y = -10, .z = 100},
                           .max = {.x = 50, .y = 300, .z = 140}};
        const auto keys = unwrap(frame.overlapping(box, 3)).keys();
        CHECK(std::ranges::is_sorted(keys));
        CHECK(keys.size() == 3U * 4U * 2U); // x cells 2..4, y 3..6, z 4..5
        for (const auto key : keys) {
            const auto b = frame.bounds(key);
            const bool touches = b.min.x < box.max.x && box.min.x < b.max.x &&
                                 b.min.y < box.max.y && box.min.y < b.max.y &&
                                 b.min.z < box.max.z && box.min.z < b.max.z;
            CHECK(touches);
        }
    }
    SECTION("clipped to the root") {
        const WorldBox huge{.min = {.x = -100000, .y = -100000, .z = -100000},
                            .max = {.x = 100000, .y = 100000, .z = 100000}};
        CHECK(unwrap(frame.overlapping(huge, 3)) ==
              CellSpan{.depth = 3, .x0 = 0, .x1 = 7, .y0 = 0, .y1 = 7, .z0 = 0, .z1 = 7});
        CHECK(unwrap(frame.overlapping(huge, 0)).keys() == std::vector{CellKey::root()});
    }
    SECTION("empty or outside") {
        CHECK_FALSE(frame.overlapping(
            WorldBox{.min = {.x = 5, .y = 5, .z = 5}, .max = {.x = 5, .y = 6, .z = 6}}, 3));
        CHECK_FALSE(frame.overlapping(
            WorldBox{.min = {.x = 512, .y = 0, .z = 0}, .max = {.x = 600, .y = 1, .z = 1}}, 3));
    }
}
