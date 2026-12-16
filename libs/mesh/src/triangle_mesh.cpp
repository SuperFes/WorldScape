#include <ws/mesh/triangle_mesh.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <limits>
#include <numeric>
#include <tuple>
#include <unordered_map>
#include <utility>

namespace ws::mesh {

namespace {

constexpr std::uint32_t unused = std::numeric_limits<std::uint32_t>::max();

bool position_less(const dmath::Vec3& a, const dmath::Vec3& b) noexcept {
    return std::tie(a.x, a.y, a.z) < std::tie(b.x, b.y, b.z);
}

// Rotating keeps the winding; only the starting corner changes.
std::array<std::uint32_t, 3> lowest_first(const std::array<std::uint32_t, 3>& c) noexcept {
    if (c[1] < c[0] && c[1] < c[2]) {
        return {c[1], c[2], c[0]};
    }
    if (c[2] < c[0] && c[2] < c[1]) {
        return {c[2], c[0], c[1]};
    }
    return c;
}

std::uint64_t edge_key(std::uint32_t from, std::uint32_t to) noexcept {
    return (std::uint64_t{from} << 32U) | std::uint64_t{to};
}

} // namespace

Status validate(const TriangleMesh& mesh) {
    for (std::size_t v = 0; v < mesh.positions.size(); ++v) {
        const dmath::Vec3& p = mesh.positions[v];
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("vertex {} is not finite", v));
        }
    }
    if (mesh.positions.size() > std::numeric_limits<std::uint32_t>::max()) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("{} vertices exceed 32-bit indices", mesh.positions.size()));
    }
    for (std::size_t t = 0; t < mesh.triangles.size(); ++t) {
        const auto& c = mesh.triangles[t].corners;
        for (const std::uint32_t corner : c) {
            if (corner >= mesh.positions.size()) {
                return make_error(ErrorCode::InvalidArgument,
                                  std::format("triangle {} uses vertex {} of {}", t, corner,
                                              mesh.positions.size()));
            }
        }
        if (c[0] == c[1] || c[1] == c[2] || c[2] == c[0]) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("triangle {} repeats a corner", t));
        }
    }
    return {};
}

TriangleMesh canonical(const TriangleMesh& mesh) {
    std::vector<bool> used(mesh.positions.size(), false);
    for (const Triangle& t : mesh.triangles) {
        for (const std::uint32_t corner : t.corners) {
            used.at(corner) = true;
        }
    }

    std::vector<std::uint32_t> order;
    order.reserve(mesh.positions.size());
    for (std::uint32_t v = 0; v < mesh.positions.size(); ++v) {
        if (used[v]) {
            order.push_back(v);
        }
    }
    // Stable, so coincident vertices (pinch points) keep their relative order.
    std::ranges::stable_sort(order, [&](std::uint32_t a, std::uint32_t b) {
        return position_less(mesh.positions[a], mesh.positions[b]);
    });

    TriangleMesh out;
    out.positions.reserve(order.size());
    std::vector<std::uint32_t> remap(mesh.positions.size(), unused);
    for (const std::uint32_t v : order) {
        remap[v] = static_cast<std::uint32_t>(out.positions.size());
        out.positions.push_back(mesh.positions[v]);
    }

    out.triangles.reserve(mesh.triangles.size());
    for (const Triangle& t : mesh.triangles) {
        out.triangles.push_back(Triangle{
            .corners =
                lowest_first({remap[t.corners[0]], remap[t.corners[1]], remap[t.corners[2]]}),
            .material = t.material});
    }
    std::ranges::sort(out.triangles, [](const Triangle& a, const Triangle& b) {
        return std::tie(a.corners, a.material) < std::tie(b.corners, b.material);
    });
    return out;
}

bool is_closed(const TriangleMesh& mesh) {
    if (!validate(mesh) || mesh.triangles.empty()) {
        return false;
    }
    // Each directed edge once, and its reverse exactly once.
    std::unordered_map<std::uint64_t, std::uint32_t> directed;
    directed.reserve(mesh.triangles.size() * 3);
    for (const Triangle& t : mesh.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t from = t.corners[k];
            const std::uint32_t to = t.corners[(k + 1) % 3];
            if (++directed[edge_key(from, to)] > 1) {
                return false;
            }
        }
    }
    return std::ranges::all_of(directed, [&](const auto& entry) {
        const auto from = static_cast<std::uint32_t>(entry.first >> 32U);
        const auto to = static_cast<std::uint32_t>(entry.first & 0xFFFF'FFFFU);
        return directed.contains(edge_key(to, from));
    });
}

double signed_volume(const TriangleMesh& mesh) {
    if (mesh.positions.empty()) {
        return 0.0;
    }
    // Relative to one vertex so a mesh far from the origin keeps its precision.
    const dmath::Vec3 origin = mesh.positions.front();
    double six_volume = 0.0;
    for (const Triangle& t : mesh.triangles) {
        const dmath::Vec3 a = mesh.positions.at(t.corners[0]) - origin;
        const dmath::Vec3 b = mesh.positions.at(t.corners[1]) - origin;
        const dmath::Vec3 c = mesh.positions.at(t.corners[2]) - origin;
        six_volume += dmath::triple(a, b, c);
    }
    return six_volume / 6.0;
}

} // namespace ws::mesh
