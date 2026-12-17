#include <ws/mesh/cluster_lod.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

namespace {

using ws::dmath::Vec3;
using ws::mesh::Cluster;
using ws::mesh::ClusterLod;
using ws::mesh::ClusterLodOptions;
using ws::mesh::MaterialId;
using ws::mesh::Triangle;
using ws::mesh::TriangleMesh;
using ws::testing::unwrap;

// Rough ground: an open n x n sheet over [0, size]^2, two materials split down the middle.
TriangleMesh ground(std::uint32_t n, double size) {
    TriangleMesh mesh;
    for (std::uint32_t j = 0; j <= n; ++j) {
        for (std::uint32_t i = 0; i <= n; ++i) {
            const double x = size * i / n;
            const double y = size * j / n;
            const double z = (0.8 * std::sin(x * 0.5) * std::cos(y * 0.4)) +
                             (0.15 * std::sin((x * 2.1) + (y * 1.3))) +
                             (0.04 * std::cos((x * 5.3) - (y * 4.1)));
            mesh.positions.push_back(Vec3{.x = x, .y = y, .z = z});
        }
    }
    const auto at = [n](std::uint32_t i, std::uint32_t j) { return (j * (n + 1)) + i; };
    for (std::uint32_t j = 0; j < n; ++j) {
        for (std::uint32_t i = 0; i < n; ++i) {
            const MaterialId material = i < n / 2 ? 1 : 2;
            mesh.triangles.push_back(Triangle{.corners = {at(i, j), at(i + 1, j), at(i + 1, j + 1)},
                                              .material = material});
            mesh.triangles.push_back(Triangle{.corners = {at(i, j), at(i + 1, j + 1), at(i, j + 1)},
                                              .material = material});
        }
    }
    return mesh;
}

ClusterLodOptions small_groups() {
    return ClusterLodOptions{.max_triangles = 64, .max_vertices = 64, .group_size = 2.5};
}

using Point = std::tuple<double, double, double>;

Point point(const TriangleMesh& mesh, std::uint32_t v) {
    const Vec3& p = mesh.positions.at(v);
    return {p.x, p.y, p.z};
}

// Directed edges by position, counted.
std::map<std::pair<Point, Point>, int> edges(const std::vector<const TriangleMesh*>& meshes) {
    std::map<std::pair<Point, Point>, int> out;
    for (const TriangleMesh* mesh : meshes) {
        for (const Triangle& t : mesh->triangles) {
            for (std::size_t k = 0; k < 3; ++k) {
                ++out[{point(*mesh, t.corners.at(k)), point(*mesh, t.corners.at((k + 1) % 3))}];
            }
        }
    }
    return out;
}

// Edges with no partner running the other way, by position.
std::set<std::pair<Point, Point>> outline(const std::vector<const TriangleMesh*>& meshes) {
    const auto all = edges(meshes);
    std::set<std::pair<Point, Point>> out;
    for (const auto& [edge, count] : all) {
        if (!all.contains({edge.second, edge.first})) {
            out.insert(edge);
        }
    }
    return out;
}

// The outline's points: where edges may be split but corners never move.
std::set<Point> outline_points(const std::vector<const TriangleMesh*>& meshes) {
    std::set<Point> out;
    for (const auto& [a, b] : outline(meshes)) {
        out.insert(a);
        out.insert(b);
    }
    return out;
}

// Each triangle's material, keyed by its corners' positions.
std::map<std::set<Point>, MaterialId> materials(const std::vector<const TriangleMesh*>& meshes) {
    std::map<std::set<Point>, MaterialId> out;
    for (const TriangleMesh* mesh : meshes) {
        for (const Triangle& t : mesh->triangles) {
            out[{point(*mesh, t.corners[0]), point(*mesh, t.corners[1]),
                 point(*mesh, t.corners[2])}] = t.material;
        }
    }
    return out;
}

std::vector<const TriangleMesh*> meshes_of(const ClusterLod& lod,
                                           const std::vector<std::size_t>& nodes) {
    std::vector<const TriangleMesh*> out;
    out.reserve(nodes.size());
    for (const std::size_t n : nodes) {
        out.push_back(&lod.nodes.at(n).cluster.mesh);
    }
    return out;
}

const TriangleMesh& full_detail() {
    static const TriangleMesh mesh = ground(40, 20.0);
    return mesh;
}

// Built once and shared, since building is the slow part.
const ClusterLod& built() {
    static const ClusterLod lod =
        unwrap(ws::mesh::build_cluster_lod(full_detail(), small_groups(), 4));
    return lod;
}

} // namespace

TEST_CASE("split_into_clusters covers every triangle once within the limits",
          "[mesh][cluster_lod]") {
    const ClusterLodOptions options = small_groups();
    const auto clusters = unwrap(ws::mesh::split_into_clusters(full_detail(), options));
    std::size_t triangles = 0;
    std::vector<const TriangleMesh*> meshes;
    for (const Cluster& c : clusters) {
        CHECK(c.mesh.triangles.size() <= options.max_triangles);
        CHECK(c.mesh.positions.size() <= options.max_vertices);
        CHECK(c.error == 0.0);
        triangles += c.mesh.triangles.size();
        meshes.push_back(&c.mesh);
    }
    CHECK(triangles == full_detail().triangles.size());
    CHECK(edges(meshes) == edges({&full_detail()}));
    CHECK(materials(meshes) == materials({&full_detail()}));
}

TEST_CASE("simplify_group halves a group and keeps its outline", "[mesh][cluster_lod]") {
    const ClusterLodOptions options = small_groups();
    const auto clusters = unwrap(ws::mesh::split_into_clusters(full_detail(), options));
    const std::vector<Cluster> members(clusters.begin(), clusters.begin() + 6);
    const auto group = unwrap(ws::mesh::simplify_group(members, members, options));
    REQUIRE(group.simplified);

    std::vector<const TriangleMesh*> before;
    std::size_t in = 0;
    for (const Cluster& c : members) {
        before.push_back(&c.mesh);
        in += c.mesh.triangles.size();
    }
    std::vector<const TriangleMesh*> after;
    std::size_t out = 0;
    for (const Cluster& c : group.clusters) {
        after.push_back(&c.mesh);
        out += c.mesh.triangles.size();
        CHECK(c.error == group.error);
        CHECK(c.bounds == group.bounds);
    }
    CHECK(out <= in * 6 / 10);
    CHECK(outline(after) == outline(before));
    CHECK(group.error > 0.0);
    for (const Cluster& c : members) {
        CHECK(ws::dmath::length(c.bounds.centre - group.bounds.centre) + c.bounds.radius <=
              group.bounds.radius + 1e-9);
    }
}

TEST_CASE("build_cluster_lod narrows to a few clusters", "[mesh][cluster_lod]") {
    REQUIRE_FALSE(built().groups.empty());
    std::map<std::uint32_t, std::size_t> triangles;
    for (const ClusterLod::Node& node : built().nodes) {
        triangles[node.level] += node.cluster.mesh.triangles.size();
    }
    CHECK(triangles.size() >= 4);
    CHECK(triangles.at(0) == full_detail().triangles.size());
    CHECK(triangles.at(1) < triangles.at(0) * 7 / 10);
    std::size_t roots = 0;
    for (const ClusterLod::Node& node : built().nodes) {
        roots += node.used_by == ClusterLod::none ? 1 : 0;
    }
    CHECK(roots < 16);
}

TEST_CASE("every cluster lies within its claimed error of full detail", "[mesh][cluster_lod]") {
    const ws::mesh::NearestTriangles near{full_detail()};
    for (const ClusterLod::Node& node : built().nodes) {
        const TriangleMesh& mesh = node.cluster.mesh;
        double worst = 0.0;
        for (const Triangle& t : mesh.triangles) {
            const Vec3& a = mesh.positions.at(t.corners[0]);
            const Vec3& b = mesh.positions.at(t.corners[1]);
            const Vec3& c = mesh.positions.at(t.corners[2]);
            for (const auto& [u, v] :
                 {std::pair{0.0, 0.0}, std::pair{0.5, 0.0}, std::pair{0.0, 0.5},
                  std::pair{0.5, 0.5}, std::pair{1.0 / 3, 1.0 / 3}}) {
                worst = std::max(worst,
                                 unwrap(near.nearest(a + ((b - a) * u) + ((c - a) * v))).distance);
            }
        }
        CHECK(worst <= node.cluster.error + 1e-9);
        if (node.used_by != ClusterLod::none) {
            CHECK(built().groups.at(node.used_by).error >= node.cluster.error);
        }
    }
}

TEST_CASE("any view selects a watertight surface with the full outline", "[mesh][cluster_lod]") {
    const auto full_outline = outline_points({&full_detail()});
    std::set<std::size_t> sizes;
    for (const double height : {1.0, 4.0, 15.0, 60.0, 400.0, 5000.0}) {
        for (const double across : {-10.0, 10.0, 30.0}) {
            const ws::mesh::View view{.eye = Vec3{.x = across, .y = 5.0, .z = height},
                                      .pixels_per_unit = 900.0,
                                      .pixel_error = 0.5};
            const auto chosen = ws::mesh::select(built(), view);
            const auto meshes = meshes_of(built(), chosen);
            for (const auto& [edge, count] : edges(meshes)) {
                CHECK(count == 1);
            }
            // Open edges only along the sheet's own edge.
            for (const Point& p : outline_points(meshes)) {
                CHECK(full_outline.contains(p));
            }
            sizes.insert(chosen.size());
        }
    }
    CHECK(sizes.size() > 2);
}

TEST_CASE("build_cluster_lod gives the same answer on any number of threads",
          "[mesh][cluster_lod]") {
    const TriangleMesh mesh = ground(24, 12.0);
    const auto one = unwrap(ws::mesh::build_cluster_lod(mesh, small_groups(), 1));
    const auto many = unwrap(ws::mesh::build_cluster_lod(mesh, small_groups(), 6));
    REQUIRE(one.nodes.size() == many.nodes.size());
    REQUIRE(one.groups.size() == many.groups.size());
    for (std::size_t n = 0; n < one.nodes.size(); ++n) {
        CHECK(one.nodes[n].cluster.mesh == many.nodes[n].cluster.mesh);
        CHECK(one.nodes[n].cluster.error == many.nodes[n].cluster.error);
        CHECK(one.nodes[n].used_by == many.nodes[n].used_by);
    }
}

TEST_CASE("cluster LOD refuses options it cannot honour", "[mesh][cluster_lod]") {
    const TriangleMesh mesh = ground(4, 2.0);
    CHECK_FALSE(
        ws::mesh::build_cluster_lod(mesh, ClusterLodOptions{.max_triangles = 1000}).has_value());
    CHECK_FALSE(
        ws::mesh::build_cluster_lod(mesh, ClusterLodOptions{.group_size = 0.0}).has_value());
    CHECK_FALSE(
        ws::mesh::build_cluster_lod(mesh, ClusterLodOptions{.reference_depth = 0}).has_value());
    CHECK_FALSE(ws::mesh::simplify_group({}, {}, ClusterLodOptions{}).has_value());
}

TEST_CASE("group_cell_box holds what group_cell puts in the cell", "[mesh][cluster_lod]") {
    const ClusterLodOptions options = small_groups();
    for (const std::uint32_t level : {0U, 1U, 5U, 13U}) {
        for (const Vec3 p :
             {Vec3{.x = 0.1, .y = -3.7, .z = 12.0}, Vec3{.x = 1e4, .y = -2e3, .z = 7.5},
              Vec3{.x = -0.001, .y = 0.0, .z = 1e-9}}) {
            const auto cell = ws::mesh::group_cell({.centre = p, .radius = 1.0}, level, options);
            const auto box = ws::mesh::group_cell_box(level, cell, options);
            const double slack = 1e-9 * (1.0 + ws::dmath::length(p));
            CHECK(p.x >= box.min.x - slack);
            CHECK(p.y >= box.min.y - slack);
            CHECK(p.z >= box.min.z - slack);
            CHECK(p.x <= box.max.x + slack);
            CHECK(p.y <= box.max.y + slack);
            CHECK(p.z <= box.max.z + slack);
        }
    }
}
