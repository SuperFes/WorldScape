#include <ws/surface/column.hpp>

#include <ws/dmath/math.hpp>
#include <ws/mesh/solid.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

using namespace ws::surface;
using Catch::Approx;
using ws::dmath::Vec3;
using ws::geodesic::Lattice;
using ws::testing::unwrap;

namespace {

constexpr ws::mesh::MaterialId rock = 1;
constexpr ws::mesh::MaterialId base = 9;

// Solid angle of the spherical triangle with unit corners a, b, c.
double solid_angle(const Vec3& a, const Vec3& b, const Vec3& c) {
    const double numerator = std::fabs(ws::dmath::triple(a, b, c));
    const double denominator =
        1.0 + ws::dmath::dot(a, b) + ws::dmath::dot(b, c) + ws::dmath::dot(c, a);
    return 2.0 * std::atan2(numerator, denominator);
}

ws::mesh::TriangleMesh build(const Lattice& lattice, const std::vector<LatticeTriangle>& region,
                             double radius, double floor) {
    const std::vector<ws::mesh::MaterialId> materials(region.size(), rock);
    const std::vector<double> radii(corners_of(lattice, region).size(), radius);
    return unwrap(column(lattice, region, materials, radii, floor, base));
}

} // namespace

TEST_CASE("a column over a cap is a closed solid of its shell's volume", "[surface][column]") {
    const Lattice lattice = unwrap(Lattice::create(6));
    const auto region =
        without_pinches(lattice, lattice.meeting(ws::dmath::normalized({.x = 1.0, .y = 0.4}), 0.2));
    const ws::mesh::TriangleMesh m = build(lattice, region, 1000.0, 900.0);
    REQUIRE(ws::mesh::validate(m));
    REQUIRE(ws::mesh::is_closed(m));
    const ws::mesh::Solid solid = unwrap(ws::mesh::Solid::from_mesh(m));
    // Flat facets cut a little off the spherical shell over the same triangles.
    double steradians = 0.0;
    for (const auto& t : region) {
        const auto c = lattice.corners(t);
        steradians += solid_angle(Lattice::direction(c[0]), Lattice::direction(c[1]),
                                  Lattice::direction(c[2]));
    }
    const double shell = steradians * ((1000.0 * 1000.0 * 1000.0) - (900.0 * 900.0 * 900.0)) / 3.0;
    CHECK(solid.volume() < shell);
    CHECK(solid.volume() == Approx(shell).epsilon(1e-3));
    // Top triangles keep their material; the floor and walls take the base.
    std::size_t tops = 0;
    for (const auto& t : m.triangles) {
        tops += t.material == rock ? 1 : 0;
    }
    CHECK(tops == region.size());
}

TEST_CASE("a column follows radii varying across it", "[surface][column]") {
    const Lattice lattice = unwrap(Lattice::create(7));
    const auto region = without_pinches(
        lattice, lattice.meeting(ws::dmath::normalized({.y = -1.0, .z = 0.3}), 0.1));
    const auto corners = corners_of(lattice, region);
    std::vector<double> radii;
    for (const auto& v : corners) {
        const Vec3 d = Lattice::direction(v);
        radii.push_back(1000.0 + (20.0 * std::sin(40.0 * d.x) * std::cos(30.0 * d.z)));
    }
    const std::vector<ws::mesh::MaterialId> materials(region.size(), rock);
    const auto m = unwrap(column(lattice, region, materials, radii, 950.0, base));
    REQUIRE(ws::mesh::is_closed(m));
    const ws::mesh::Solid solid = unwrap(ws::mesh::Solid::from_mesh(m));
    CHECK(solid.volume() > 0.0);
    // Each corner stands at its radius.
    for (std::size_t k = 0; k < corners.size(); ++k) {
        CHECK(ws::dmath::length(m.positions[k]) == Approx(radii[k]).epsilon(1e-15));
    }
}

TEST_CASE("triangles touching at a vertex are joined before standing a column on them",
          "[surface][column]") {
    const Lattice lattice = unwrap(Lattice::create(3));
    // Two upward triangles meeting only at the corner (1, 1) of face 0.
    const std::vector<LatticeTriangle> pinched{{.face = 0, .down = false, .i = 0, .j = 1},
                                               {.face = 0, .down = false, .i = 1, .j = 0}};
    const std::vector<ws::mesh::MaterialId> materials(pinched.size(), rock);
    const std::vector<double> radii(corners_of(lattice, pinched).size(), 1000.0);
    CHECK_FALSE(column(lattice, pinched, materials, radii, 900.0, base));
    const auto joined = without_pinches(lattice, pinched);
    CHECK(joined.size() > pinched.size());
    const auto m = build(lattice, joined, 1000.0, 900.0);
    CHECK(ws::mesh::is_closed(m));
    CHECK(ws::mesh::Solid::from_mesh(m));
}

TEST_CASE("a column around a hole is a closed ring", "[surface][column]") {
    const Lattice lattice = unwrap(Lattice::create(5));
    const Vec3 axis = ws::dmath::normalized({.x = 0.2, .y = 0.3, .z = 1.0});
    const auto inner = lattice.meeting(axis, 0.05);
    std::vector<LatticeTriangle> ring;
    for (const auto& t : lattice.meeting(axis, 0.2)) {
        if (std::ranges::find(inner, t) == inner.end()) {
            ring.push_back(t);
        }
    }
    const auto m = build(lattice, without_pinches(lattice, ring), 1000.0, 900.0);
    CHECK(ws::mesh::is_closed(m));
    CHECK(ws::mesh::Solid::from_mesh(m));
}

TEST_CASE("columns that cannot stand are refused", "[surface][column]") {
    const Lattice lattice = unwrap(Lattice::create(2));
    const std::vector<LatticeTriangle> one{{.face = 4, .down = false, .i = 1, .j = 1}};
    const std::vector<ws::mesh::MaterialId> materials{rock};
    const std::vector<double> radii(3, 1000.0);
    CHECK(column(lattice, one, materials, radii, 900.0, base));
    CHECK_FALSE(column(lattice, one, {}, radii, 900.0, base));
    CHECK_FALSE(column(lattice, one, materials, std::vector<double>(2, 1000.0), 900.0, base));
    CHECK_FALSE(column(lattice, one, materials, radii, 1000.0, base));
    CHECK_FALSE(column(lattice, one, materials, radii, 0.0, base));
    CHECK_FALSE(
        column(lattice, one, materials,
               std::vector<double>{1000.0, std::numeric_limits<double>::quiet_NaN(), 1000.0}, 900.0,
               base));
    // The whole sphere has no outline to stand walls on.
    std::vector<LatticeTriangle> all = lattice.meeting({.z = 1.0}, std::numbers::pi);
    const std::vector<ws::mesh::MaterialId> everywhere(all.size(), rock);
    CHECK_FALSE(column(lattice, all, everywhere,
                       std::vector<double>(corners_of(lattice, all).size(), 1000.0), 900.0, base));
}
