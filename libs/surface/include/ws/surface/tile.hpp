#pragma once

#include <ws/core/result.hpp>
#include <ws/geodesic/lattice.hpp>
#include <ws/mesh/triangle_mesh.hpp>
#include <ws/model/evaluate.hpp>

#include <array>
#include <cstdint>

namespace ws::surface {

// A triangle of the geodesic lattice whose ground is made in one piece. The 20 faces of the
// icosahedron are the coarsest tiles; each splits into the four tiles of the next level within it.
// A tile's sides are arcs of great circles running down to the centre, so the ground crosses them
// at lattice vertices however high it stands.
struct TileKey {
    std::uint8_t level = 0;
    geodesic::Lattice::Triangle triangle;
    friend constexpr auto operator<=>(const TileKey&, const TileKey&) = default;
};

[[nodiscard]] TileKey root_tile(std::uint8_t face) noexcept;
// The four tiles splitting this one, the one in the middle last.
[[nodiscard]] std::array<TileKey, 4> children(const TileKey& key);
// The tile this one splits; the tile must not be a root.
[[nodiscard]] TileKey parent(const TileKey& key);
// The tile of the same level across each side, side k running from corner k to corner k + 1
// counter-clockwise, across faces of the icosahedron too.
[[nodiscard]] std::array<TileKey, 3> neighbours(const TileKey& key);
// Counter-clockwise seen from outside.
[[nodiscard]] std::array<geodesic::Lattice::Vertex, 3> corners(const TileKey& key);

// How finely a tile's ground is made: its lattice split 2^steps_log2 times along each side, and
// twice that along each side marked finer, to meet the vertices of neighbours split a level finer
// there. Neighbouring tiles differing by a level at most then share every vertex along their
// sides exactly.
struct TileShape {
    int steps_log2 = 5;
    std::array<bool, 3> finer_sides{};
};

struct TileGround {
    // In metres from the planet's centre, open along the tile's sides.
    mesh::TriangleMesh ground;
    // How far the ground at full detail strays from this one, estimated from the ground a level
    // finer at the middle of each edge; nothing when the tile is made at full detail.
    double error = 0.0;
};

// The tile's lattice at `shape`'s level raised to the ground, each facet of the material just below
// the ground at most of its corners. The same vertices as patches make from the lattice at that
// level. The lattice must be no finer than `full_level`, the level patches make the ground at.
//
// `field` must make a height field over the tile's directions.
[[nodiscard]] Result<TileGround> ground_on_tile(const model::Evaluator& field, const TileKey& key,
                                                const TileShape& shape, int full_level);

} // namespace ws::surface
