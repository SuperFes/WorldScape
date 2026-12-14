#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::geodesic {

namespace detail {
struct GridParts;
} // namespace detail

using CellId = std::uint32_t;
using TriangleId = std::uint32_t;

// Corner cells counter-clockwise seen from outside the sphere.
struct Triangle {
    std::array<CellId, 3> cells{};
};

// A direction's place on the grid: the triangle it falls in and weights for interpolating values
// held at that triangle's cells. Weights are non-negative and sum to 1; they are continuous across
// triangle edges, so interpolated fields have no seams.
struct Location {
    TriangleId triangle = 0;
    std::array<CellId, 3> cells{};
    std::array<double, 3> weights{};
};

// A sphere divided into near-equal cells: an icosahedron whose faces are split into
// frequency^2 triangles, projected onto the unit sphere. Cells are the triangle corners and own
// the region closer to them than to any other corner: 12 pentagons, the rest hexagons. There are
// 10 * frequency^2 + 2 cells, so the resolution is chosen by cell count, never by planet size.
//
// Construction and queries are deterministic: the same frequency gives bit-identical geometry
// everywhere, and a query's answer does not depend on earlier queries.
class Grid {
public:
    static constexpr int max_frequency = 2048;

    // InvalidArgument unless 1 <= frequency <= max_frequency.
    [[nodiscard]] static Result<Grid> create(int frequency);
    // The frequency whose cell count is closest to `cells`, within [1, max_frequency].
    [[nodiscard]] static int frequency_for_cells(std::uint64_t cells) noexcept;

    [[nodiscard]] int frequency() const noexcept { return frequency_; }
    [[nodiscard]] std::size_t cell_count() const noexcept { return centres_.size(); }
    [[nodiscard]] std::size_t triangle_count() const noexcept { return triangles_.size(); }

    // Unit vector to the cell's centre.
    [[nodiscard]] const dmath::Vec3& centre(CellId cell) const;
    // Solid angle in steradians; all cells sum to 4 pi.
    [[nodiscard]] double area(CellId cell) const;
    // Adjacent cells, counter-clockwise seen from outside: 5 for the 12 pentagons, otherwise 6.
    [[nodiscard]] std::span<const CellId> neighbours(CellId cell) const;
    [[nodiscard]] const Triangle& triangle(TriangleId id) const;
    // Triangles across each edge: entry k is across the edge from corner k to corner k+1.
    [[nodiscard]] const std::array<TriangleId, 3>& adjacent(TriangleId id) const;

    // The cell whose centre is closest to `direction` (any non-zero length). Ties go to the lower
    // id.
    [[nodiscard]] CellId nearest(const dmath::Vec3& direction) const;
    [[nodiscard]] Location locate(const dmath::Vec3& direction) const;

private:
    explicit Grid(detail::GridParts parts);

    // Start for the walks: a cell near `direction`, found from its icosahedron face.
    [[nodiscard]] CellId first_guess(const dmath::Vec3& direction) const;

    int frequency_ = 0;
    std::vector<dmath::Vec3> centres_;
    std::vector<double> areas_;
    std::vector<std::uint32_t> neighbour_offsets_;
    std::vector<CellId> neighbour_cells_;
    std::vector<Triangle> triangles_;
    std::vector<std::array<TriangleId, 3>> adjacent_;
    // One incident triangle per cell, to start a triangle walk.
    std::vector<TriangleId> cell_triangle_;
    // The 20 icosahedron faces: corner directions and the cells along their sub-lattice.
    std::array<std::array<dmath::Vec3, 3>, 20> face_corners_{};
    std::array<dmath::Vec3, 20> face_centres_{};
    std::vector<CellId> face_lattice_;
};

} // namespace ws::geodesic
