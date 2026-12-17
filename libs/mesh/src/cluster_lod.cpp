#include <ws/mesh/cluster_lod.hpp>

#include <ws/core/parallel.hpp>
#include <ws/core/unsafe.hpp>

#include <meshoptimizer.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace ws::mesh {

using dmath::Vec3;

namespace {

// A group still holding more than this share of its triangles is not worth a level.
constexpr double stuck_share = 0.85;
// Each retry locks more vertices, so a few always settle it or show it cannot be done.
constexpr int simplify_attempts = 8;
// meshoptimizer's suggested balance between full clusters and tight ones.
constexpr float fill_weight = 0.5F;
constexpr std::uint32_t max_levels = 64;

std::uint64_t edge_key(std::uint32_t from, std::uint32_t to) noexcept {
    return (std::uint64_t{from} << 32U) | std::uint64_t{to};
}

std::uint64_t undirected_key(std::uint32_t a, std::uint32_t b) noexcept {
    return a < b ? edge_key(a, b) : edge_key(b, a);
}

Status check(const ClusterLodOptions& options) {
    // meshoptimizer's own limits for cluster sizes.
    if (options.max_triangles < 2 || options.max_triangles > 512 || options.max_vertices < 3 ||
        options.max_vertices > 256) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("clusters of {} triangles and {} vertices are out of range",
                                      options.max_triangles, options.max_vertices));
    }
    if (!std::isfinite(options.group_size) || options.group_size <= 0.0) {
        return make_error(ErrorCode::InvalidArgument, "group size must be finite and positive");
    }
    if (options.reference_depth == 0) {
        return make_error(ErrorCode::InvalidArgument, "reference depth must be at least 1");
    }
    if (!std::isfinite(options.normal_weight) || options.normal_weight < 0.0F) {
        return make_error(ErrorCode::InvalidArgument, "normal weight must be finite, not negative");
    }
    return {};
}

// meshoptimizer works in floats; positions relative to the mesh's low corner keep that accurate
// however far from the origin the mesh sits.
std::vector<float> local_positions(const std::vector<Vec3>& positions) {
    Vec3 low = positions.empty() ? Vec3{} : positions.front();
    for (const Vec3& p : positions) {
        low = Vec3{.x = std::min(low.x, p.x), .y = std::min(low.y, p.y), .z = std::min(low.z, p.z)};
    }
    std::vector<float> out;
    out.reserve(positions.size() * 3);
    for (const Vec3& p : positions) {
        out.push_back(static_cast<float>(p.x - low.x));
        out.push_back(static_cast<float>(p.y - low.y));
        out.push_back(static_cast<float>(p.z - low.z));
    }
    return out;
}

std::vector<std::uint32_t> flat_indices(const TriangleMesh& mesh) {
    std::vector<std::uint32_t> out;
    out.reserve(mesh.triangles.size() * 3);
    for (const Triangle& t : mesh.triangles) {
        out.insert(out.end(), t.corners.begin(), t.corners.end());
    }
    return out;
}

// The meshes' triangles over one vertex per position, ordered so the result does not depend on
// the order of the meshes.
TriangleMesh weld(std::span<const TriangleMesh* const> meshes) {
    TriangleMesh out;
    std::map<std::tuple<double, double, double>, std::uint32_t> ids;
    for (const TriangleMesh* mesh : meshes) {
        std::vector<std::uint32_t> remap(mesh->positions.size());
        for (std::size_t v = 0; v < remap.size(); ++v) {
            const Vec3& p = mesh->positions[v];
            const auto [it, added] =
                ids.try_emplace({p.x, p.y, p.z}, static_cast<std::uint32_t>(out.positions.size()));
            if (added) {
                out.positions.push_back(p);
            }
            remap[v] = it->second;
        }
        for (const Triangle& t : mesh->triangles) {
            out.triangles.push_back(Triangle{
                .corners = {remap.at(t.corners[0]), remap.at(t.corners[1]), remap.at(t.corners[2])},
                .material = t.material});
        }
    }
    return canonical(out);
}

TriangleMesh weld_clusters(std::span<const Cluster> clusters) {
    std::vector<const TriangleMesh*> meshes;
    meshes.reserve(clusters.size());
    for (const Cluster& c : clusters) {
        meshes.push_back(&c.mesh);
    }
    return weld(meshes);
}

Sphere sphere_around(const TriangleMesh& mesh) {
    Vec3 sum;
    for (const Vec3& p : mesh.positions) {
        sum = sum + p;
    }
    const Vec3 centre = sum / static_cast<double>(std::max<std::size_t>(mesh.positions.size(), 1));
    double radius = 0.0;
    for (const Vec3& p : mesh.positions) {
        radius = std::max(radius, length(p - centre));
    }
    return Sphere{.centre = centre, .radius = radius};
}

// Holds every member's sphere, so a parent's bounds never sit nearer the eye than a child's.
Sphere sphere_around(std::span<const Cluster> members) {
    Vec3 sum;
    double weight = 0.0;
    for (const Cluster& c : members) {
        // Weighted by size so large members pull the centre; never zero, so points count too.
        const double w = c.bounds.radius + 1e-9;
        sum = sum + (c.bounds.centre * w);
        weight += w;
    }
    const Vec3 centre = sum / weight;
    double radius = 0.0;
    for (const Cluster& c : members) {
        radius = std::max(radius, length(c.bounds.centre - centre) + c.bounds.radius);
    }
    return Sphere{.centre = centre, .radius = radius};
}

struct Meshlets {
    std::vector<meshopt_Meshlet> meshlets;
    std::vector<unsigned> vertices;
    std::vector<unsigned char> triangles;
};

Meshlets build_meshlets(const TriangleMesh& mesh, const ClusterLodOptions& options) {
    const std::vector<std::uint32_t> indices = flat_indices(mesh);
    const std::vector<float> positions = local_positions(mesh.positions);
    const std::size_t min_triangles = std::max<std::size_t>(options.max_triangles / 2, 1);
    Meshlets out;
    out.meshlets.resize(
        meshopt_buildMeshletsBound(indices.size(), options.max_vertices, min_triangles));
    out.vertices.resize(indices.size());
    out.triangles.resize(indices.size());
    WS_UNSAFE_BUFFER_BEGIN
    const std::size_t count = meshopt_buildMeshletsSpatial(
        out.meshlets.data(), out.vertices.data(), out.triangles.data(), indices.data(),
        indices.size(), positions.data(), mesh.positions.size(), sizeof(float) * 3,
        options.max_vertices, min_triangles, options.max_triangles, fill_weight);
    WS_UNSAFE_BUFFER_END
    out.meshlets.resize(count);
    return out;
}

std::array<std::uint32_t, 3> lowest_first(const std::array<std::uint32_t, 3>& c) noexcept {
    if (c[1] < c[0] && c[1] < c[2]) {
        return {c[1], c[2], c[0]};
    }
    if (c[2] < c[0] && c[2] < c[1]) {
        return {c[2], c[0], c[1]};
    }
    return c;
}

// The mesh cut into clusters, each over its own copy of the vertices it uses.
std::vector<TriangleMesh> split(const TriangleMesh& mesh, const ClusterLodOptions& options) {
    std::map<std::array<std::uint32_t, 3>, MaterialId> materials;
    for (const Triangle& t : mesh.triangles) {
        materials.emplace(lowest_first(t.corners), t.material);
    }
    const Meshlets built = build_meshlets(mesh, options);
    std::vector<TriangleMesh> out;
    out.reserve(built.meshlets.size());
    for (const meshopt_Meshlet& m : built.meshlets) {
        TriangleMesh cluster;
        std::vector<std::uint32_t> global(m.vertex_count);
        for (std::uint32_t v = 0; v < m.vertex_count; ++v) {
            global[v] = built.vertices.at(m.vertex_offset + v);
            cluster.positions.push_back(mesh.positions.at(global[v]));
        }
        for (std::uint32_t t = 0; t < m.triangle_count; ++t) {
            std::array<std::uint32_t, 3> local{};
            for (std::size_t k = 0; k < 3; ++k) {
                local.at(k) = built.triangles.at(m.triangle_offset + (t * 3) + k);
            }
            const auto original =
                lowest_first({global.at(local[0]), global.at(local[1]), global.at(local[2])});
            const auto found = materials.find(original);
            cluster.triangles.push_back(
                Triangle{.corners = local,
                         .material = found == materials.end() ? MaterialId{0} : found->second});
        }
        out.push_back(canonical(cluster));
    }
    return out;
}

// Vertices on the welded group's open edges: where it meets other groups or the mesh's edge.
std::vector<unsigned char> outline_locks(const TriangleMesh& mesh) {
    std::unordered_set<std::uint64_t> edges;
    for (const Triangle& t : mesh.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            edges.insert(edge_key(t.corners.at(k), t.corners.at((k + 1) % 3)));
        }
    }
    std::vector<unsigned char> locks(mesh.positions.size(), 0);
    for (const Triangle& t : mesh.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t a = t.corners.at(k);
            const std::uint32_t b = t.corners.at((k + 1) % 3);
            if (!edges.contains(edge_key(b, a))) {
                locks[a] = meshopt_SimplifyVertex_Lock;
                locks[b] = meshopt_SimplifyVertex_Lock;
            }
        }
    }
    return locks;
}

std::vector<float> vertex_normals(const TriangleMesh& mesh) {
    std::vector<Vec3> sums(mesh.positions.size());
    for (const Triangle& t : mesh.triangles) {
        const Vec3& a = mesh.positions[t.corners[0]];
        const Vec3 n = cross(mesh.positions[t.corners[1]] - a, mesh.positions[t.corners[2]] - a);
        for (const std::uint32_t c : t.corners) {
            sums[c] = sums[c] + n;
        }
    }
    std::vector<float> out;
    out.reserve(sums.size() * 3);
    for (const Vec3& s : sums) {
        const Vec3 n = normalized(s);
        out.push_back(static_cast<float>(n.x));
        out.push_back(static_cast<float>(n.y));
        out.push_back(static_cast<float>(n.z));
    }
    return out;
}

// Locks every vertex of a triangle touching any of `ends`.
void lock_around(const TriangleMesh& mesh, const std::unordered_set<std::uint32_t>& ends,
                 std::vector<unsigned char>& locks) {
    for (const Triangle& t : mesh.triangles) {
        const bool touches =
            std::ranges::any_of(t.corners, [&](std::uint32_t c) { return ends.contains(c); });
        if (touches) {
            for (const std::uint32_t c : t.corners) {
                locks[c] = meshopt_SimplifyVertex_Lock;
            }
        }
    }
}

// Ends of new edges joining two locked vertices. Such an edge cuts across the group's outline
// where the neighbour might cut the other way, overlapping it.
std::unordered_set<std::uint32_t> shortcut_ends(const TriangleMesh& input,
                                                const std::vector<std::uint32_t>& output,
                                                const std::vector<unsigned char>& outline) {
    std::unordered_set<std::uint64_t> before;
    for (const Triangle& t : input.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            before.insert(undirected_key(t.corners.at(k), t.corners.at((k + 1) % 3)));
        }
    }
    std::unordered_set<std::uint32_t> ends;
    for (std::size_t t = 0; t + 2 < output.size(); t += 3) {
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint32_t a = output[t + k];
            const std::uint32_t b = output[t + ((k + 1) % 3)];
            if (outline[a] != 0 && outline[b] != 0 && !before.contains(undirected_key(a, b))) {
                ends.insert(a);
                ends.insert(b);
            }
        }
    }
    return ends;
}

// Ends of edges two output triangles run along the same way: the simplifier folded there.
std::unordered_set<std::uint32_t> fold_ends(const std::vector<std::uint32_t>& output) {
    std::unordered_map<std::uint64_t, int> uses;
    for (std::size_t t = 0; t + 2 < output.size(); t += 3) {
        for (std::size_t k = 0; k < 3; ++k) {
            ++uses[edge_key(output[t + k], output[t + ((k + 1) % 3)])];
        }
    }
    std::unordered_set<std::uint32_t> ends;
    for (const auto& [key, count] : uses) {
        if (count > 1) {
            ends.insert(static_cast<std::uint32_t>(key >> 32U));
            ends.insert(static_cast<std::uint32_t>(key & 0xffffffffU));
        }
    }
    return ends;
}

// Half the triangles with the outline held, or nothing when that cannot be done cleanly.
std::optional<std::vector<std::uint32_t>> simplify_welded(const TriangleMesh& input,
                                                          const ClusterLodOptions& options) {
    const std::vector<std::uint32_t> indices = flat_indices(input);
    const std::vector<float> positions = local_positions(input.positions);
    const std::vector<float> normals = vertex_normals(input);
    const std::vector<unsigned char> outline = outline_locks(input);
    std::vector<unsigned char> locks = outline;
    const std::array<float, 3> weights{options.normal_weight, options.normal_weight,
                                       options.normal_weight};
    const std::size_t target = (indices.size() / 6) * 3;
    for (int attempt = 0; attempt < simplify_attempts; ++attempt) {
        std::vector<std::uint32_t> out(indices.size());
        float error = 0.0F;
        WS_UNSAFE_BUFFER_BEGIN
        const std::size_t kept = meshopt_simplifyWithAttributes(
            out.data(), indices.data(), indices.size(), positions.data(), input.positions.size(),
            sizeof(float) * 3, normals.data(), sizeof(float) * 3, weights.data(), weights.size(),
            locks.data(), target, std::numeric_limits<float>::max(), meshopt_SimplifyErrorAbsolute,
            &error);
        WS_UNSAFE_BUFFER_END
        out.resize(kept);
        if (const auto ends = shortcut_ends(input, out, outline); !ends.empty()) {
            lock_around(input, ends, locks);
            continue;
        }
        const auto folds = fold_ends(out);
        if (folds.empty()) {
            return out;
        }
        for (const std::uint32_t v : folds) {
            locks[v] = meshopt_SimplifyVertex_Lock;
        }
    }
    return std::nullopt;
}

// The output triangles, each taking the material of the input surface at its middle.
TriangleMesh coarse_mesh(const TriangleMesh& input, const std::vector<std::uint32_t>& indices) {
    const NearestTriangles near{input};
    TriangleMesh out{.positions = input.positions, .triangles = {}};
    for (std::size_t t = 0; t + 2 < indices.size(); t += 3) {
        const std::array<std::uint32_t, 3> corners{indices[t], indices[t + 1], indices[t + 2]};
        const Vec3 middle = (input.positions[corners[0]] + input.positions[corners[1]] +
                             input.positions[corners[2]]) /
                            3.0;
        const auto hit = near.nearest(middle);
        out.triangles.push_back(
            Triangle{.corners = corners,
                     .material = hit ? input.triangles.at(hit->triangle).material : MaterialId{0}});
    }
    return canonical(out);
}

double largest_error(std::span<const Cluster> clusters) noexcept {
    double out = 0.0;
    for (const Cluster& c : clusters) {
        out = std::max(out, c.error);
    }
    return out;
}

} // namespace

namespace {

struct Grid {
    double size = 0.0;
    std::array<double, 3> shift{};
};

Grid grid_at(std::uint32_t level, const ClusterLodOptions& options) noexcept {
    // Repeated products rather than pow, so every platform gets the same grid.
    double size = options.group_size;
    for (std::uint32_t l = 0; l < level; ++l) {
        size *= std::numbers::sqrt2;
    }
    // Irrational steps keep each level's grid from lining up with the ones below.
    const double l = level;
    return Grid{.size = size,
                .shift = {std::fmod(l * 0.6180339887, 1.0),
                          std::fmod((l * 0.4142135624) + 0.3, 1.0),
                          std::fmod((l * 0.7320508076) + 0.6, 1.0)}};
}

} // namespace

GroupCell group_cell(const Sphere& bounds, std::uint32_t level,
                     const ClusterLodOptions& options) noexcept {
    const Grid grid = grid_at(level, options);
    const auto cell = [&](double v, double s) {
        return static_cast<std::int64_t>(std::floor((v / grid.size) - s));
    };
    return {cell(bounds.centre.x, grid.shift[0]), cell(bounds.centre.y, grid.shift[1]),
            cell(bounds.centre.z, grid.shift[2])};
}

BoxBounds group_cell_box(std::uint32_t level, const GroupCell& cell,
                         const ClusterLodOptions& options) noexcept {
    const Grid grid = grid_at(level, options);
    const auto low = [&](std::size_t axis) {
        return (static_cast<double>(cell.at(axis)) + grid.shift.at(axis)) * grid.size;
    };
    const Vec3 min{.x = low(0), .y = low(1), .z = low(2)};
    return BoxBounds{.min = min, .max = min + Vec3{.x = grid.size, .y = grid.size, .z = grid.size}};
}

Result<std::vector<Cluster>> split_into_clusters(const TriangleMesh& mesh,
                                                 const ClusterLodOptions& options) {
    if (Status valid = validate(mesh); !valid) {
        return std::unexpected{std::move(valid).error()};
    }
    if (Status ok = check(options); !ok) {
        return std::unexpected{std::move(ok).error()};
    }
    const std::array<const TriangleMesh*, 1> one{&mesh};
    std::vector<Cluster> out;
    for (TriangleMesh& part : split(weld(one), options)) {
        const Sphere bounds = sphere_around(part);
        out.push_back(Cluster{.mesh = std::move(part), .error = 0.0, .bounds = bounds});
    }
    return out;
}

Result<SimplifiedGroup> simplify_group(std::span<const Cluster> members,
                                       std::span<const Cluster> reference,
                                       const ClusterLodOptions& options) {
    if (Status ok = check(options); !ok) {
        return std::unexpected{std::move(ok).error()};
    }
    if (members.empty() || reference.empty()) {
        return make_error(ErrorCode::InvalidArgument, "a group needs members and a reference");
    }
    const TriangleMesh input = weld_clusters(members);
    const auto simplified = simplify_welded(input, options);
    if (!simplified || static_cast<double>(simplified->size()) >
                           stuck_share * static_cast<double>(input.triangles.size() * 3)) {
        return SimplifiedGroup{};
    }
    const TriangleMesh coarse = coarse_mesh(input, *simplified);
    const TriangleMesh finer = weld_clusters(reference);
    // Both ways: coarse surface far from the finer one shows as a bump, finer surface far from
    // the coarse one as a dent.
    auto out_of = furthest_distance(coarse, NearestTriangles{finer}, options.measure);
    if (!out_of) {
        return std::unexpected{std::move(out_of).error()};
    }
    auto in_of = furthest_distance(finer, NearestTriangles{coarse}, options.measure);
    if (!in_of) {
        return std::unexpected{std::move(in_of).error()};
    }
    const double measured = std::max(out_of->at_most, in_of->at_most) + largest_error(reference);
    SimplifiedGroup out{.simplified = true,
                        .clusters = {},
                        .error = std::max(largest_error(members), measured),
                        .bounds = sphere_around(members)};
    for (TriangleMesh& part : split(coarse, options)) {
        out.clusters.push_back(
            Cluster{.mesh = std::move(part), .error = out.error, .bounds = out.bounds});
    }
    return out;
}

namespace {

// The finer clusters beneath `members` at `level` or below: members made higher up are replaced
// by the members of the group that made them until none is.
std::vector<Cluster> descendants(const ClusterLod& lod, std::span<const std::uint32_t> members,
                                 std::uint32_t level) {
    std::vector<std::uint32_t> pending(members.begin(), members.end());
    std::set<std::uint32_t> found;
    while (!pending.empty()) {
        const std::uint32_t n = pending.back();
        pending.pop_back();
        const ClusterLod::Node& node = lod.nodes.at(n);
        if (node.level <= level || node.made_by == ClusterLod::none) {
            found.insert(n);
            continue;
        }
        const auto& below = lod.groups.at(node.made_by).members;
        pending.insert(pending.end(), below.begin(), below.end());
    }
    std::vector<Cluster> out;
    out.reserve(found.size());
    for (const std::uint32_t n : found) {
        out.push_back(lod.nodes[n].cluster);
    }
    return out;
}

struct LevelGroup {
    std::vector<std::uint32_t> members;
    SimplifiedGroup result;
};

Result<std::vector<LevelGroup>> simplify_level(const ClusterLod& lod,
                                               const std::vector<std::uint32_t>& active,
                                               std::uint32_t level,
                                               const ClusterLodOptions& options, unsigned threads) {
    std::map<GroupCell, std::vector<std::uint32_t>> cells;
    for (const std::uint32_t n : active) {
        cells[group_cell(lod.nodes[n].cluster.bounds, level, options)].push_back(n);
    }
    std::vector<LevelGroup> groups;
    groups.reserve(cells.size());
    for (auto& [cell, members] : cells) {
        groups.push_back(LevelGroup{.members = std::move(members), .result = {}});
    }
    const std::uint32_t reference_level =
        level + 1 > options.reference_depth ? level + 1 - options.reference_depth : 0;
    Status done = parallel_for(groups.size(), threads, "lod", [&](std::size_t g) -> Status {
        std::vector<Cluster> members;
        for (const std::uint32_t n : groups[g].members) {
            members.push_back(lod.nodes[n].cluster);
        }
        const std::vector<Cluster> reference = descendants(lod, groups[g].members, reference_level);
        auto result = simplify_group(members, reference, options);
        if (!result) {
            return std::unexpected{std::move(result).error()};
        }
        groups[g].result = std::move(*result);
        return {};
    });
    if (!done) {
        return std::unexpected{std::move(done).error()};
    }
    return groups;
}

} // namespace

Result<ClusterLod> build_cluster_lod(const TriangleMesh& mesh, const ClusterLodOptions& options,
                                     unsigned threads) {
    auto level0 = split_into_clusters(mesh, options);
    if (!level0) {
        return std::unexpected{std::move(level0).error()};
    }
    ClusterLod lod;
    std::vector<std::uint32_t> active;
    for (Cluster& c : *level0) {
        active.push_back(static_cast<std::uint32_t>(lod.nodes.size()));
        lod.nodes.push_back(ClusterLod::Node{.cluster = std::move(c)});
    }
    for (std::uint32_t level = 0; level < max_levels && active.size() > 1; ++level) {
        auto groups = simplify_level(lod, active, level, options, threads);
        if (!groups) {
            return std::unexpected{std::move(groups).error()};
        }
        std::vector<std::uint32_t> next;
        bool any = false;
        for (LevelGroup& g : *groups) {
            if (!g.result.simplified) {
                next.insert(next.end(), g.members.begin(), g.members.end());
                continue;
            }
            any = true;
            const auto index = static_cast<std::uint32_t>(lod.groups.size());
            ClusterLod::Group group{.level = level,
                                    .members = g.members,
                                    .made = {},
                                    .error = g.result.error,
                                    .bounds = g.result.bounds};
            for (const std::uint32_t m : g.members) {
                lod.nodes[m].used_by = index;
            }
            for (Cluster& c : g.result.clusters) {
                group.made.push_back(static_cast<std::uint32_t>(lod.nodes.size()));
                next.push_back(group.made.back());
                lod.nodes.push_back(ClusterLod::Node{
                    .cluster = std::move(c), .level = level + 1, .made_by = index});
            }
            lod.groups.push_back(std::move(group));
        }
        if (!any) {
            break;
        }
        active = std::move(next);
    }
    return lod;
}

bool close_enough(double error, const Sphere& bounds, const View& view) noexcept {
    if (!std::isfinite(error)) {
        return false;
    }
    if (error <= 0.0) {
        return true;
    }
    const double distance = length(bounds.centre - view.eye) - bounds.radius;
    return distance > 0.0 && error * view.pixels_per_unit <= view.pixel_error * distance;
}

std::vector<std::size_t> select(const ClusterLod& lod, const View& view) {
    std::vector<std::size_t> out;
    for (std::size_t n = 0; n < lod.nodes.size(); ++n) {
        const ClusterLod::Node& node = lod.nodes[n];
        if (!close_enough(node.cluster.error, node.cluster.bounds, view)) {
            continue;
        }
        if (node.used_by != ClusterLod::none) {
            const ClusterLod::Group& parent = lod.groups.at(node.used_by);
            if (close_enough(parent.error, parent.bounds, view)) {
                continue;
            }
        }
        out.push_back(n);
    }
    return out;
}

} // namespace ws::mesh
