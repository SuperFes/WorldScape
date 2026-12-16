#include <ws/surface/column.hpp>

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <utility>

namespace ws::surface {

namespace {

using Edge = std::pair<LatticeVertex, LatticeVertex>;

// Edges of the region's outline, each in the direction its triangle winds it: those whose
// reverse no triangle of the region has.
std::vector<Edge> outline(const geodesic::Lattice& lattice,
                          std::span<const LatticeTriangle> triangles) {
    std::vector<Edge> edges;
    edges.reserve(3 * triangles.size());
    for (const LatticeTriangle& t : triangles) {
        const auto c = lattice.corners(t);
        for (std::size_t k = 0; k < c.size(); ++k) {
            edges.emplace_back(c.at(k), c.at((k + 1) % c.size()));
        }
    }
    std::ranges::sort(edges);
    const auto [first, last] = std::ranges::unique(edges);
    edges.erase(first, last);
    std::vector<Edge> out;
    for (const Edge& e : edges) {
        if (!std::ranges::binary_search(edges, Edge{e.second, e.first})) {
            out.push_back(e);
        }
    }
    return out;
}

} // namespace

std::vector<LatticeTriangle> without_pinches(const geodesic::Lattice& lattice,
                                             std::vector<LatticeTriangle> region) {
    std::ranges::sort(region);
    const auto [first, last] = std::ranges::unique(region);
    region.erase(first, last);
    while (true) {
        // A vertex leaving the outline more than once is where the region touches itself: the
        // outline comes sorted, so its edges leaving one vertex lie together.
        const std::vector<Edge> edges = outline(lattice, region);
        std::vector<LatticeTriangle> added;
        for (std::size_t k = 1; k < edges.size(); ++k) {
            if (edges[k].first == edges[k - 1].first) {
                const LatticeVertex& v = edges[k].first;
                for (const LatticeTriangle& t : lattice.around(v)) {
                    if (!std::ranges::binary_search(region, t)) {
                        added.push_back(t);
                    }
                }
            }
        }
        if (added.empty()) {
            return region;
        }
        region.insert(region.end(), added.begin(), added.end());
        std::ranges::sort(region);
        const auto [from, to] = std::ranges::unique(region);
        region.erase(from, to);
    }
}

std::vector<LatticeVertex> corners_of(const geodesic::Lattice& lattice,
                                      std::span<const LatticeTriangle> triangles) {
    std::vector<LatticeVertex> out;
    out.reserve(triangles.size() * 3);
    for (const LatticeTriangle& t : triangles) {
        const auto c = lattice.corners(t);
        out.insert(out.end(), c.begin(), c.end());
    }
    std::ranges::sort(out);
    const auto [first, last] = std::ranges::unique(out);
    out.erase(first, last);
    return out;
}

Result<mesh::TriangleMesh> column(const geodesic::Lattice& lattice,
                                  std::span<const LatticeTriangle> triangles,
                                  std::span<const mesh::MaterialId> materials,
                                  std::span<const double> radii, double floor_radius,
                                  mesh::MaterialId base) {
    if (materials.size() != triangles.size()) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{} materials for {} column triangles", materials.size(),
                                      triangles.size()));
    }
    const std::vector<LatticeVertex> corners = corners_of(lattice, triangles);
    if (radii.size() != corners.size()) {
        return make_error(ErrorCode::InvalidArgument, std::format("{} radii for {} column corners",
                                                                  radii.size(), corners.size()));
    }
    if (!(floor_radius > 0.0) || !std::isfinite(floor_radius)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("a column's floor lies at radius {}", floor_radius));
    }
    if (!std::ranges::all_of(radii,
                             [&](double r) { return r > floor_radius && std::isfinite(r); })) {
        return make_error(ErrorCode::InvalidArgument,
                          "a column's top must lie above its floor everywhere");
    }
    const std::vector<Edge> edges = outline(lattice, triangles);
    if (edges.empty()) {
        return make_error(ErrorCode::InvalidArgument, "a column's triangles have no outline");
    }
    // The outline comes sorted, so edges leaving one vertex lie together.
    for (std::size_t k = 1; k < edges.size(); ++k) {
        if (edges[k].first == edges[k - 1].first) {
            return make_error(ErrorCode::InvalidArgument,
                              "a column's triangles touch themselves at a vertex");
        }
    }

    // Tops first, then the same directions on the floor.
    const auto count = static_cast<std::uint32_t>(corners.size());
    mesh::TriangleMesh m;
    m.positions.reserve(2 * corners.size());
    for (std::size_t k = 0; k < corners.size(); ++k) {
        m.positions.push_back(geodesic::Lattice::direction(corners[k]) * radii[k]);
    }
    for (const LatticeVertex& v : corners) {
        m.positions.push_back(geodesic::Lattice::direction(v) * floor_radius);
    }
    const auto top = [&](const LatticeVertex& v) {
        return static_cast<std::uint32_t>(std::ranges::lower_bound(corners, v) - corners.begin());
    };
    m.triangles.reserve((2 * triangles.size()) + (2 * edges.size()));
    for (std::size_t k = 0; k < triangles.size(); ++k) {
        const auto c = lattice.corners(triangles[k]);
        const std::array<std::uint32_t, 3> t{top(c[0]), top(c[1]), top(c[2])};
        m.triangles.push_back({.corners = t, .material = materials[k]});
        m.triangles.push_back(
            {.corners = {t[0] + count, t[2] + count, t[1] + count}, .material = base});
    }
    // An outline edge a to b winds the region counter-clockwise, so the wall faces outward
    // with b's top, a's top and a's foot counter-clockwise.
    for (const auto& [from, to] : edges) {
        const std::uint32_t a = top(from);
        const std::uint32_t b = top(to);
        m.triangles.push_back({.corners = {b, a, a + count}, .material = base});
        m.triangles.push_back({.corners = {b, a + count, b + count}, .material = base});
    }
    return m;
}

} // namespace ws::surface
