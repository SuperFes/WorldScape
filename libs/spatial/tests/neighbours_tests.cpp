#include <ws/spatial/neighbours.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstdint>
#include <limits>
#include <set>
#include <tuple>

using namespace ws::spatial;
using ws::testing::unwrap;

namespace {

CellKey key(std::uint8_t depth, std::uint64_t x, std::uint64_t y, std::uint64_t z) {
    return unwrap(CellKey::from_coord(CellCoord{.depth = depth, .x = x, .y = y, .z = z}));
}

int nonzero_axes(CellStep s) {
    return (s.dx != 0 ? 1 : 0) + (s.dy != 0 ? 1 : 0) + (s.dz != 0 ? 1 : 0);
}

int expected_axes(std::size_t index) {
    if (index < face_step_count) {
        return 1;
    }
    if (index < face_step_count + edge_step_count) {
        return 2;
    }
    return 3;
}

} // namespace

TEST_CASE("neighbour steps cover faces, then edges, then corners", "[spatial][neighbours]") {
    std::set<std::tuple<std::int64_t, std::int64_t, std::int64_t>> unique;
    for (std::size_t i = 0; i < neighbour_steps.size(); ++i) {
        const CellStep s = neighbour_steps.at(i);
        CHECK(nonzero_axes(s) == expected_axes(i));
        unique.emplace(s.dx, s.dy, s.dz);
    }
    CHECK(unique.size() == 26);
    STATIC_CHECK(face_step_count + edge_step_count + corner_step_count == 26);
}

TEST_CASE("faces map to unit steps and opposite faces cancel", "[spatial][neighbours]") {
    STATIC_CHECK(step_of(Face::PosX) == CellStep{.dx = 1});
    STATIC_CHECK(step_of(Face::NegY) == CellStep{.dy = -1});
    STATIC_CHECK(step_of(Face::PosZ) == CellStep{.dz = 1});
    for (const Face f : all_faces) {
        const CellStep a = step_of(f);
        const CellStep b = step_of(opposite(f));
        CHECK(nonzero_axes(a) == 1);
        CHECK(CellStep{.dx = a.dx + b.dx, .dy = a.dy + b.dy, .dz = a.dz + b.dz} == CellStep{});
        CHECK(opposite(opposite(f)) == f);
        CHECK(std::ranges::count(neighbour_steps, a) == 1);
    }
}

TEST_CASE("an interior cell has 26 distinct same-depth neighbours", "[spatial][neighbours]") {
    const CellKey k = key(30, 1'000'000, 2'000'000, 3'000'000);
    std::set<CellKey> seen;
    for (const CellStep s : neighbour_steps) {
        const CellKey n = unwrap(offset_cell(k, s));
        CHECK(n.depth() == 30);
        CHECK(n.coord() == CellCoord{.depth = 30,
                                     .x = static_cast<std::uint64_t>(1'000'000 + s.dx),
                                     .y = static_cast<std::uint64_t>(2'000'000 + s.dy),
                                     .z = static_cast<std::uint64_t>(3'000'000 + s.dz)});
        CHECK(offset_cell(n, CellStep{.dx = -s.dx, .dy = -s.dy, .dz = -s.dz}) == k);
        seen.insert(n);
    }
    CHECK(seen.size() == 26);
    CHECK_FALSE(seen.contains(k));
}

TEST_CASE("neighbours outside the root do not exist", "[spatial][neighbours]") {
    CHECK_FALSE(face_neighbour(CellKey::root(), Face::PosX));
    CHECK(offset_cell(CellKey::root(), CellStep{}) == CellKey::root());

    const CellKey corner = key(4, 0, 0, 15);
    CHECK_FALSE(face_neighbour(corner, Face::NegX));
    CHECK_FALSE(face_neighbour(corner, Face::NegY));
    CHECK_FALSE(face_neighbour(corner, Face::PosZ));
    CHECK(face_neighbour(corner, Face::PosX) == key(4, 1, 0, 15));
    CHECK(face_neighbour(corner, Face::NegZ) == key(4, 0, 0, 14));

    const auto existing = std::ranges::count_if(
        neighbour_steps, [&](CellStep s) { return offset_cell(corner, s).has_value(); });
    CHECK(existing == 7);
}

TEST_CASE("large steps are bounded and never overflow", "[spatial][neighbours]") {
    constexpr std::int64_t big = std::numeric_limits<std::int64_t>::max();
    const CellKey k = key(max_depth, 5, 5, 5);
    CHECK_FALSE(offset_cell(k, CellStep{.dx = big}));
    CHECK_FALSE(offset_cell(k, CellStep{.dy = std::numeric_limits<std::int64_t>::min()}));
    const auto last = static_cast<std::int64_t>((std::uint64_t{1} << max_depth) - 1);
    CHECK(offset_cell(k, CellStep{.dz = last - 5}) == key(max_depth, 5, 5, (1ULL << 42U) - 1));
    CHECK_FALSE(offset_cell(k, CellStep{.dz = last - 4}));
}
