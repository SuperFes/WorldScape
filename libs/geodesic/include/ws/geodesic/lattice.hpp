#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>

#include <array>
#include <compare>
#include <cstdint>
#include <vector>

namespace ws::geodesic {

// The sphere divided as finely as any detail needs with nothing stored: each icosahedron face is
// split into 4^level triangles, a triangular lattice of frequency 2^level, projected from the
// centre onto the unit sphere. Every lattice edge is an arc of a great circle.
//
// Vertices are named by the icosahedron corners they lie between and their integer weight towards
// each, so a vertex shared by several faces has one name, and its direction is worked out from
// that name alone: bit-identical whichever face, triangle or level it is reached from. A vertex
// of a coarser level is a vertex of every finer one, at the same direction.
class Lattice {
public:
    static constexpr int max_level = 30;
    static constexpr std::uint8_t no_corner = 0xFF;

    struct Vertex {
        // Ascending; unused slots hold no_corner with no weight.
        std::array<std::uint8_t, 3> corners{no_corner, no_corner, no_corner};
        // Towards each corner, summing to the frequency.
        std::array<std::uint32_t, 3> weights{};
        friend constexpr auto operator<=>(const Vertex&, const Vertex&) = default;
    };

    // In a face whose corners are a, b and c counter-clockwise from outside, the point (i, j)
    // weighs i towards b, j towards c and the rest towards a. The upward triangle at (i, j) has
    // corners (i, j), (i + 1, j), (i, j + 1); the downward one (i + 1, j), (i + 1, j + 1),
    // (i, j + 1).
    struct Triangle {
        std::uint8_t face = 0;
        bool down = false;
        std::uint32_t i = 0;
        std::uint32_t j = 0;
        friend constexpr auto operator<=>(const Triangle&, const Triangle&) = default;
    };

    // InvalidArgument unless 0 <= level <= max_level.
    [[nodiscard]] static Result<Lattice> create(int level);
    // The coarsest level whose edges are all at most `angle` radians long; max_level when none is.
    [[nodiscard]] static int level_for(double angle) noexcept;

    [[nodiscard]] int level() const noexcept { return level_; }
    [[nodiscard]] std::uint32_t frequency() const noexcept { return std::uint32_t{1} << level_; }
    // No edge is longer than this many radians.
    [[nodiscard]] double longest_edge() const noexcept;

    // Of face (0 to 19) at (i, j), i + j at most the frequency.
    [[nodiscard]] Vertex vertex(std::uint8_t face, std::uint32_t i, std::uint32_t j) const;
    // Counter-clockwise seen from outside.
    [[nodiscard]] std::array<Vertex, 3> corners(const Triangle& t) const;
    // Unit length. A name's weights carry its frequency, so no lattice is needed.
    [[nodiscard]] static dmath::Vec3 direction(const Vertex& v);

    // Every triangle reaching within `angle` radians of `axis`, and perhaps a few more around
    // them: none that reaches it is left out. In face order, then the order of their subdivision.
    [[nodiscard]] std::vector<Triangle> meeting(const dmath::Vec3& axis, double angle) const;
    // The triangles with a corner at v: six, or five at the icosahedron's corners.
    [[nodiscard]] std::vector<Triangle> around(const Vertex& v) const;

private:
    explicit Lattice(int level) noexcept : level_(level) {}

    int level_ = 0;
};

} // namespace ws::geodesic
