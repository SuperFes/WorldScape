#include <ws/mesh/simplify.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <tuple>
#include <utility>

namespace {

using ws::dmath::Vec3;
using ws::mesh::MaterialId;
using ws::mesh::Triangle;
using ws::mesh::TriangleMesh;
using ws::testing::unwrap;

constexpr std::uint32_t side = 32;

// An open sheet of side x side quads, left half one material, right half another.
TriangleMesh sheet(double height_scale) {
    TriangleMesh mesh;
    for (std::uint32_t j = 0; j <= side; ++j) {
        for (std::uint32_t i = 0; i <= side; ++i) {
            const double x = i;
            const double y = j;
            mesh.positions.push_back(
                Vec3{.x = x, .y = y, .z = height_scale * std::sin(x * 0.2) * std::cos(y * 0.15)});
        }
    }
    const auto at = [](std::uint32_t i, std::uint32_t j) { return (j * (side + 1)) + i; };
    for (std::uint32_t j = 0; j < side; ++j) {
        for (std::uint32_t i = 0; i < side; ++i) {
            const MaterialId material = i < side / 2 ? 1 : 2;
            mesh.triangles.push_back(Triangle{.corners = {at(i, j), at(i + 1, j), at(i + 1, j + 1)},
                                              .material = material});
            mesh.triangles.push_back(Triangle{.corners = {at(i, j), at(i + 1, j + 1), at(i, j + 1)},
                                              .material = material});
        }
    }
    return mesh;
}

using Point = std::tuple<double, double, double>;
using Edge = std::pair<Point, Point>;

Point point(const TriangleMesh& mesh, std::uint32_t v) {
    const Vec3& p = mesh.positions.at(v);
    return {p.x, p.y, p.z};
}

// Edges by position, each with the materials of the triangles on its two sides.
std::map<Edge, std::multiset<MaterialId>> edge_sides(const TriangleMesh& mesh) {
    std::map<Edge, std::multiset<MaterialId>> out;
    for (const Triangle& t : mesh.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            Point a = point(mesh, t.corners.at(k));
            Point b = point(mesh, t.corners.at((k + 1) % 3));
            if (b < a) {
                std::swap(a, b);
            }
            out[{a, b}].insert(t.material);
        }
    }
    return out;
}

// Edges with one side only (the mesh's own border) or two materials (a material border).
std::set<Edge> borders(const TriangleMesh& mesh) {
    std::set<Edge> out;
    for (const auto& [edge, sides] : edge_sides(mesh)) {
        if (sides.size() == 1 || *sides.begin() != *sides.rbegin()) {
            out.insert(edge);
        }
    }
    return out;
}

} // namespace

TEST_CASE("simplify collapses flat ground but keeps every border", "[mesh][simplify]") {
    const TriangleMesh flat = sheet(0.0);
    const auto result =
        unwrap(ws::mesh::simplify(flat, {.target_triangles = 0, .max_error = 1e-3}));

    CHECK(result.mesh.triangles.size() < flat.triangles.size() / 4);
    CHECK(result.error <= 1e-3);
    CHECK(borders(result.mesh) == borders(flat));
    for (const Triangle& t : result.mesh.triangles) {
        CHECK((t.material == 1 || t.material == 2));
    }
}

TEST_CASE("simplify stays within the error bound on rolling ground", "[mesh][simplify]") {
    const TriangleMesh rolling = sheet(2.0);
    const auto loose =
        unwrap(ws::mesh::simplify(rolling, {.target_triangles = 0, .max_error = 0.2}));
    const auto tight =
        unwrap(ws::mesh::simplify(rolling, {.target_triangles = 0, .max_error = 0.01}));

    CHECK(loose.error <= 0.2);
    CHECK(tight.error <= 0.01);
    CHECK(loose.mesh.triangles.size() < tight.mesh.triangles.size());
    CHECK(tight.mesh.triangles.size() <= rolling.triangles.size());
    CHECK(borders(loose.mesh) == borders(rolling));
}

TEST_CASE("simplify stops at the triangle target", "[mesh][simplify]") {
    const TriangleMesh rolling = sheet(2.0);
    const auto generous =
        unwrap(ws::mesh::simplify(rolling, {.target_triangles = 0, .max_error = 100.0}));
    const auto capped =
        unwrap(ws::mesh::simplify(rolling, {.target_triangles = 1200, .max_error = 100.0}));
    CHECK(capped.mesh.triangles.size() > generous.mesh.triangles.size());
    CHECK(capped.mesh.triangles.size() <= 1200);
}

TEST_CASE("simplify is deterministic", "[mesh][simplify]") {
    const TriangleMesh rolling = sheet(2.0);
    const ws::mesh::SimplifyOptions options{.target_triangles = 0, .max_error = 0.05};
    CHECK(unwrap(ws::mesh::simplify(rolling, options)).mesh ==
          unwrap(ws::mesh::simplify(rolling, options)).mesh);
}

TEST_CASE("simplify rejects bad options and meshes", "[mesh][simplify]") {
    CHECK_FALSE(ws::mesh::simplify(sheet(1.0), {.target_triangles = 0, .max_error = -1.0}));
    CHECK_FALSE(
        ws::mesh::simplify(sheet(1.0), {.target_triangles = 0,
                                        .max_error = std::numeric_limits<double>::quiet_NaN()}));
    auto broken = sheet(1.0);
    broken.triangles.front().corners[0] = 1'000'000;
    CHECK_FALSE(ws::mesh::simplify(broken, {.target_triangles = 0, .max_error = 0.1}));
    CHECK(unwrap(ws::mesh::simplify(TriangleMesh{}, {})).mesh.triangles.empty());
}
