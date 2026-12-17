#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/mesh/distance.hpp>
#include <ws/mesh/sheet.hpp>
#include <ws/mesh/triangle_mesh.hpp>

#include <array>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

// Level of detail as a hierarchy of clusters built up from full detail. Each level groups the
// clusters below it, simplifies each group as a whole with the group's outline held fixed, and
// splits the result into new clusters. Groups sit on a grid shifted against the level below, so
// outlines held fixed at one level fall inside a group, and get simplified, at the next.
//
// Every cluster carries a guaranteed bound on how far its surface lies from full detail. Drawing
// each cluster whose own error looks small enough but whose parent's does not gives a watertight
// surface whatever the view.
namespace ws::mesh {

struct Sphere {
    dmath::Vec3 centre;
    double radius = 0.0;

    friend bool operator==(const Sphere&, const Sphere&) = default;
};

struct ClusterLodOptions {
    // Mesh shading hardware limits.
    std::uint32_t max_triangles = 128;
    std::uint32_t max_vertices = 128;
    // Side of the cubes grouping the clusters of level 0, in mesh units; each level up grows it
    // by sqrt(2).
    double group_size = 5.0;
    // Each group's error is measured against its descendants this many levels down, or full
    // detail when nearer. Deeper is tighter but costs more.
    std::uint32_t reference_depth = 3;
    // How much the simplifier weighs keeping normals against keeping positions.
    float normal_weight = 0.02F;
    // How closely each level's error is measured.
    FurthestOptions measure{};
};

// One cluster: up to the option's triangle and vertex counts.
struct Cluster {
    TriangleMesh mesh;
    // The group that made it: how far its surface lies from full detail, and a sphere around the
    // whole group. Zero error at level 0.
    double error = 0.0;
    Sphere bounds;

    friend bool operator==(const Cluster&, const Cluster&) = default;
};

// Where a cluster goes at a level: the cube its bounds' centre falls in.
using GroupCell = std::array<std::int64_t, 3>;
[[nodiscard]] GroupCell group_cell(const Sphere& bounds, std::uint32_t level,
                                   const ClusterLodOptions& options) noexcept;

// The cube of space whose clusters group_cell() puts in `cell` at `level`, in mesh units.
[[nodiscard]] BoxBounds group_cell_box(std::uint32_t level, const GroupCell& cell,
                                       const ClusterLodOptions& options) noexcept;

// Full detail split into level-0 clusters.
[[nodiscard]] Result<std::vector<Cluster>> split_into_clusters(const TriangleMesh& mesh,
                                                               const ClusterLodOptions& options);

struct SimplifiedGroup {
    // False when the group would not simplify far enough: its members then go up a level as
    // they are and `clusters` is empty.
    bool simplified = false;
    std::vector<Cluster> clusters;
    double error = 0.0;
    Sphere bounds;
};

// One group made coarser. Depends on the members alone: their outline, wherever it meets other
// groups or the mesh's edge, stays exactly where it is. The error is measured against
// `reference`, finer clusters covering exactly the members' surface, plus their own error; the
// finer they are, the tighter the bound. The members themselves are the coarsest valid choice.
[[nodiscard]] Result<SimplifiedGroup> simplify_group(std::span<const Cluster> members,
                                                     std::span<const Cluster> reference,
                                                     const ClusterLodOptions& options);

// The whole hierarchy over one mesh, built a level at a time.
struct ClusterLod {
    static constexpr std::uint32_t none = std::numeric_limits<std::uint32_t>::max();

    struct Node {
        Cluster cluster;
        // The level that made it, 0 for full detail.
        std::uint32_t level = 0;
        // Groups that made and used it, or none.
        std::uint32_t made_by = none;
        std::uint32_t used_by = none;
    };
    // Only groups that simplified: the members of the rest went up a level unchanged.
    struct Group {
        std::uint32_t level = 0;
        std::vector<std::uint32_t> members;
        std::vector<std::uint32_t> made;
        double error = 0.0;
        Sphere bounds;
    };

    std::vector<Node> nodes;
    std::vector<Group> groups;
};

[[nodiscard]] Result<ClusterLod>
build_cluster_lod(const TriangleMesh& mesh, const ClusterLodOptions& options, unsigned threads = 0);

struct View {
    dmath::Vec3 eye;
    // Pixels a unit-sized error covers one unit from the eye.
    double pixels_per_unit = 1000.0;
    // The largest error allowed to show, in pixels.
    double pixel_error = 0.5;
};

// Whether a cluster with this error and bounds looks close enough to full detail from the view.
[[nodiscard]] bool close_enough(double error, const Sphere& bounds, const View& view) noexcept;

// The nodes to draw: each whose own error is close enough and whose parent group's is not.
[[nodiscard]] std::vector<std::size_t> select(const ClusterLod& lod, const View& view);

} // namespace ws::mesh
