#include <ws/mesh/distance.hpp>

#include <ws/dmath/random.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>

namespace {

using Catch::Matchers::WithinAbs;
using ws::dmath::Vec3;
using ws::mesh::furthest_distance;
using ws::mesh::FurthestOptions;
using ws::mesh::NearestTriangles;
using ws::mesh::Triangle;
using ws::mesh::TriangleMesh;
using ws::testing::unwrap;

// An n x n grid of quads over [0, size]^2 lifted by `height`.
TriangleMesh grid(std::uint32_t n, double size,
                  const std::function<double(double, double)>& height) {
    TriangleMesh mesh;
    for (std::uint32_t j = 0; j <= n; ++j) {
        for (std::uint32_t i = 0; i <= n; ++i) {
            const double x = size * i / n;
            const double y = size * j / n;
            mesh.positions.push_back(Vec3{.x = x, .y = y, .z = height(x, y)});
        }
    }
    const auto at = [n](std::uint32_t i, std::uint32_t j) { return (j * (n + 1)) + i; };
    for (std::uint32_t j = 0; j < n; ++j) {
        for (std::uint32_t i = 0; i < n; ++i) {
            mesh.triangles.push_back(
                Triangle{.corners = {at(i, j), at(i + 1, j), at(i + 1, j + 1)}});
            mesh.triangles.push_back(
                Triangle{.corners = {at(i, j), at(i + 1, j + 1), at(i, j + 1)}});
        }
    }
    return mesh;
}

double bumps(double x, double y) {
    return (0.6 * std::sin(x * 0.9) * std::cos(y * 0.7)) + (0.2 * std::sin((x + y) * 2.3));
}

double brute_distance(const Vec3& p, const TriangleMesh& mesh) {
    double best = std::numeric_limits<double>::infinity();
    for (const Triangle& t : mesh.triangles) {
        best = std::min(best, ws::mesh::point_triangle_distance(p, mesh.positions.at(t.corners[0]),
                                                                mesh.positions.at(t.corners[1]),
                                                                mesh.positions.at(t.corners[2])));
    }
    return best;
}

// The furthest of many points spread evenly over every triangle: a lower estimate of the truth.
double sampled_furthest(const TriangleMesh& from, const TriangleMesh& to, std::uint32_t steps) {
    double worst = 0.0;
    for (const Triangle& t : from.triangles) {
        const Vec3& a = from.positions.at(t.corners[0]);
        const Vec3& b = from.positions.at(t.corners[1]);
        const Vec3& c = from.positions.at(t.corners[2]);
        for (std::uint32_t i = 0; i <= steps; ++i) {
            for (std::uint32_t j = 0; i + j <= steps; ++j) {
                const double u = static_cast<double>(i) / steps;
                const double v = static_cast<double>(j) / steps;
                worst = std::max(worst, brute_distance(a + ((b - a) * u) + ((c - a) * v), to));
            }
        }
    }
    return worst;
}

} // namespace

TEST_CASE("point_triangle_distance finds faces, edges and corners", "[mesh][distance]") {
    const Vec3 a{.x = 0, .y = 0, .z = 0};
    const Vec3 b{.x = 2, .y = 0, .z = 0};
    const Vec3 c{.x = 0, .y = 2, .z = 0};
    CHECK_THAT(ws::mesh::point_triangle_distance(Vec3{.x = 0.5, .y = 0.5, .z = 3}, a, b, c),
               WithinAbs(3.0, 1e-12));
    CHECK_THAT(ws::mesh::point_triangle_distance(Vec3{.x = 1, .y = -1, .z = 0}, a, b, c),
               WithinAbs(1.0, 1e-12));
    CHECK_THAT(ws::mesh::point_triangle_distance(Vec3{.x = -3, .y = -4, .z = 0}, a, b, c),
               WithinAbs(5.0, 1e-12));
    CHECK_THAT(ws::mesh::point_triangle_distance(Vec3{.x = 2, .y = 2, .z = 0}, a, b, c),
               WithinAbs(std::sqrt(2.0), 1e-12));
    // Collinear corners measure as a segment.
    CHECK_THAT(ws::mesh::point_triangle_distance(Vec3{.x = 1, .y = 1, .z = 0}, a, b,
                                                 Vec3{.x = 1, .y = 0, .z = 0}),
               WithinAbs(1.0, 1e-12));
}

TEST_CASE("NearestTriangles agrees with a search of every triangle", "[mesh][distance]") {
    const TriangleMesh mesh = grid(24, 12.0, bumps);
    const NearestTriangles nearest{mesh};
    REQUIRE(nearest.size() == mesh.triangles.size());
    ws::dmath::Rng random{7};
    for (int i = 0; i < 500; ++i) {
        const Vec3 p{.x = random.uniform(-3.0, 15.0),
                     .y = random.uniform(-3.0, 15.0),
                     .z = random.uniform(-4.0, 4.0)};
        const NearestTriangles::Hit hit = unwrap(nearest.nearest(p));
        CHECK_THAT(hit.distance, WithinAbs(brute_distance(p, mesh), 1e-12));
        CHECK_THAT(nearest.distance_to(p, hit.triangle), WithinAbs(hit.distance, 1e-15));
    }
    CHECK_FALSE(NearestTriangles{TriangleMesh{}}.nearest(Vec3{}).has_value());
}

TEST_CASE("furthest_distance is exact for a surface over itself and a parallel one",
          "[mesh][distance]") {
    const TriangleMesh fine = grid(16, 8.0, [](double, double) { return 0.0; });
    const TriangleMesh coarse = grid(2, 8.0, [](double, double) { return 0.0; });
    const TriangleMesh lifted = grid(3, 8.0, [](double, double) { return 0.25; });
    const FurthestOptions options{.absolute_tolerance = 1e-4, .relative_tolerance = 0.0};

    const auto same = unwrap(furthest_distance(coarse, NearestTriangles{fine}, options));
    CHECK(same.at_least == 0.0);
    CHECK(same.at_most <= 1e-4);

    const auto offset = unwrap(furthest_distance(lifted, NearestTriangles{fine}, options));
    CHECK_THAT(offset.at_least, WithinAbs(0.25, 1e-12));
    CHECK(offset.at_most >= 0.25);
    CHECK(offset.at_most <= 0.25 + 1e-4);
}

TEST_CASE("furthest_distance bounds the true distance within its tolerance", "[mesh][distance]") {
    const TriangleMesh fine = grid(32, 12.0, bumps);
    const TriangleMesh coarse = grid(5, 12.0, bumps);
    const FurthestOptions options{.absolute_tolerance = 1e-3, .relative_tolerance = 0.01};
    for (const auto& [from, to] : {std::pair{&coarse, &fine}, std::pair{&fine, &coarse}}) {
        const auto found = unwrap(furthest_distance(*from, NearestTriangles{*to}, options));
        const double sampled = sampled_furthest(*from, *to, 12);
        CHECK(found.at_most >= sampled);
        CHECK(found.at_least <= found.at_most);
        CHECK(found.at_most - found.at_least <=
              std::max(options.absolute_tolerance, options.relative_tolerance * found.at_least) +
                  1e-12);
        CHECK(found.at_least > 0.05);
    }
}

TEST_CASE("furthest_distance refuses what it cannot measure", "[mesh][distance]") {
    const TriangleMesh mesh = grid(2, 1.0, bumps);
    CHECK_FALSE(furthest_distance(mesh, NearestTriangles{TriangleMesh{}}).has_value());
    CHECK_FALSE(
        furthest_distance(mesh, NearestTriangles{mesh}, FurthestOptions{.absolute_tolerance = 0.0})
            .has_value());
    CHECK_FALSE(
        furthest_distance(mesh, NearestTriangles{mesh}, FurthestOptions{.relative_tolerance = -1.0})
            .has_value());
    CHECK(unwrap(furthest_distance(TriangleMesh{}, NearestTriangles{TriangleMesh{}})).at_most ==
          0.0);
}
