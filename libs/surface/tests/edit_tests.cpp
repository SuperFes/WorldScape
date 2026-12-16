#include <ws/surface/edit.hpp>

#include <ws/dmath/math.hpp>
#include <ws/mesh/triangle_mesh.hpp>
#include <ws/surface/patch.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>
#include <vector>

using namespace ws::surface;
using namespace ws::model;
using ws::geodesic::Lattice;
using ws::testing::unwrap;

namespace {

constexpr ws::mesh::MaterialId rock = 1;
constexpr ws::mesh::MaterialId soil = 2;
constexpr ws::mesh::MaterialId ore = 5;
constexpr ws::mesh::MaterialId cap = 0;
constexpr double radius = 1000.0;
constexpr double edge = 0.5;

std::vector<Operation> ground_ops() {
    return {ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                    .combine = Combine::Add,
                    .material = rock},
            Displace{.seed = 5,
                     .anchor = Anchor::Surface,
                     .pattern = Pattern::Rolling,
                     .amplitude = 3.0,
                     .wavelength = 60.0,
                     .octaves = 4,
                     .gain = 0.5,
                     .reference_radius = radius}};
}

// Soil within two metres of the reference radius, rock beneath.
ws::mesh::MaterialId layered(const Vec3& p) {
    return ws::dmath::length(p) > radius - 2.0 ? soil : rock;
}

const Vec3 up = ws::dmath::normalized({.x = 0.1, .y = 0.15, .z = 1.0});

Box cell(double dx) {
    const Vec3 c = up * radius;
    const Vec3 at{.x = std::floor(c.x) + dx, .y = std::floor(c.y), .z = std::floor(c.z) - 8.0};
    return Box{.min = at, .max = at + Vec3{.x = 16.0, .y = 16.0, .z = 16.0}};
}

ws::mesh::Solid patch_in(const Box& box) {
    const Lattice lattice = unwrap(Lattice::create(Lattice::level_for(edge / radius)));
    const Evaluator field(
        ground_ops(), Sector{.axis = up, .cone = 0.1, .radii = {.lo = 900.0, .hi = 1100.0}}, edge);
    return unwrap(ground_in_box(field, lattice, box, cap));
}

using Point = std::tuple<double, double, double>;

std::set<Point> shown_on_plane(const ws::mesh::TriangleMesh& m, double x) {
    std::vector<bool> shown(m.positions.size(), false);
    for (const auto& t : m.triangles) {
        if (t.material != cap) {
            for (const auto c : t.corners) {
                shown[c] = true;
            }
        }
    }
    std::set<Point> out;
    for (std::size_t k = 0; k < m.positions.size(); ++k) {
        if (shown[k] && m.positions[k].x == x) {
            out.insert({m.positions[k].x, m.positions[k].y, m.positions[k].z});
        }
    }
    return out;
}

ShapeOp carve(const Shape& shape) {
    return ShapeOp{.shape = shape, .combine = Combine::Subtract};
}

} // namespace

TEST_CASE("carving into the ground shows what lies behind the walls", "[surface][edit]") {
    const Box box = cell(0.0);
    const ws::mesh::Solid before = patch_in(box);
    // A ball sunk into the ground, deep enough to reach the rock.
    const Vec3 centre = ((box.min + box.max) * 0.5) - (up * 1.0);
    const auto after = unwrap(apply_shape(before, carve(Sphere{.centre = centre, .radius = 4.0}),
                                          box, edge, cap, layered));
    CHECK(ws::mesh::is_closed(after.mesh()));
    CHECK(after.volume() < before.volume());
    std::set<ws::mesh::MaterialId> shown;
    for (const auto& t : after.mesh().triangles) {
        shown.insert(t.material);
    }
    CHECK(shown.contains(rock));
    CHECK(shown.contains(soil));
    CHECK_FALSE(shown.contains(std::numeric_limits<ws::mesh::MaterialId>::max()));
}

TEST_CASE("adding fills only the box's share of a shape", "[surface][edit]") {
    const Box box = cell(0.0);
    const ws::mesh::Solid before = patch_in(box);
    // A boulder on the ground, running past the box's side.
    const Vec3 on = ((box.min + box.max) * 0.5) + Vec3{.x = 7.0};
    const auto after = unwrap(apply_shape(
        before,
        ShapeOp{.shape = Capsule{.a = on, .b = on + Vec3{.x = 6.0, .z = 1.0}, .radius = 2.0},
                .combine = Combine::Add,
                .material = ore},
        box, edge, cap, layered));
    CHECK(after.volume() > before.volume());
    const auto m = after.mesh();
    CHECK(std::ranges::any_of(m.triangles, [](const auto& t) { return t.material == ore; }));
    for (const Vec3& p : m.positions) {
        REQUIRE(p.x >= box.min.x);
        REQUIRE(p.x <= box.max.x);
    }
}

TEST_CASE("edits across a seam keep neighbours meeting exactly", "[surface][edit]") {
    const Box a = cell(0.0);
    const Box b = cell(16.0);
    ws::mesh::Solid pa = patch_in(a);
    ws::mesh::Solid pb = patch_in(b);
    const Vec3 seam{.x = a.max.x, .y = (a.min.y + a.max.y) / 2, .z = (a.min.z + a.max.z) / 2};
    const Vec3 ground = up * radius;
    const Vec3 at{.x = seam.x + 0.37, .y = seam.y + 1.3, .z = ground.z - 0.6};
    const std::vector<ShapeOp> edits{
        carve(Sphere{.centre = at, .radius = 3.1}),
        ShapeOp{.shape = Capsule{.a = at + Vec3{.x = -4.0, .y = 2.0, .z = 2.0},
                                 .b = at + Vec3{.x = 3.0, .y = -1.0, .z = 2.5},
                                 .radius = 1.2},
                .combine = Combine::Add,
                .material = ore},
        carve(Capsule{.a = at + Vec3{.x = -2.0, .y = -3.0, .z = 1.0},
                      .b = at + Vec3{.x = 2.5, .y = 3.0, .z = 2.0},
                      .radius = 0.8}),
    };
    for (const ShapeOp& e : edits) {
        pa = unwrap(apply_shape(pa, e, a, edge, cap, layered));
        pb = unwrap(apply_shape(pb, e, b, edge, cap, layered));
        const auto sa = shown_on_plane(pa.mesh(), a.max.x);
        CHECK(sa.size() > 10);
        CHECK(sa == shown_on_plane(pb.mesh(), a.max.x));
    }
}

TEST_CASE("the same edit makes the same patch", "[surface][edit]") {
    const Box box = cell(0.0);
    const ws::mesh::Solid before = patch_in(box);
    const ShapeOp e = carve(Sphere{.centre = (box.min + box.max) * 0.5, .radius = 3.0});
    CHECK(unwrap(apply_shape(before, e, box, edge, cap, layered)).mesh() ==
          unwrap(apply_shape(before, e, box, edge, cap, layered)).mesh());
}

TEST_CASE("shapes that facets cannot make are refused", "[surface][edit]") {
    const Box box = cell(0.0);
    ShapeOp blended = carve(Sphere{.centre = (box.min + box.max) * 0.5, .radius = 3.0});
    blended.blend = 0.5;
    CHECK_FALSE(apply_shape(patch_in(box), blended, box, edge, cap, layered));
    CHECK_FALSE(shape_solid(Sphere{.centre = {}, .radius = 1.0}, 0.0, rock));
    CHECK(unwrap(shape_solid(Sphere{.centre = {}, .radius = 1.0}, 0.1, rock)).mesh() ==
          unwrap(shape_solid(Sphere{.centre = {}, .radius = 1.0}, 0.1, rock)).mesh());
}
