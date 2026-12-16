#include <ws/surface/edit.hpp>

#include <ws/dmath/math.hpp>
#include <ws/mesh/sheet.hpp>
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
constexpr ws::mesh::MaterialId closing = 999;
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

Patch patch_in(const Box& box) {
    const Lattice lattice = unwrap(Lattice::create(Lattice::level_for(edge / radius)));
    const Evaluator field(
        ground_ops(), Sector{.axis = up, .cone = 0.1, .radii = {.lo = 900.0, .hi = 1100.0}}, edge);
    return unwrap(ground_in_box(field, lattice, box));
}

using Point = std::tuple<double, double, double>;

std::set<Point> on_plane(const ws::mesh::TriangleMesh& m, double x) {
    std::set<Point> out;
    for (const auto& p : m.positions) {
        if (p.x == x) {
            out.insert({p.x, p.y, p.z});
        }
    }
    return out;
}

// The box's share of the solid ground beneath the patch, which must close.
double solid_volume(const Patch& patch, const Box& box) {
    const auto closed =
        unwrap(ws::mesh::close_in_box(patch.ground, bounds_of(box), patch.solid_corners, closing));
    REQUIRE(ws::mesh::is_closed(closed));
    return ws::mesh::signed_volume(closed);
}

ShapeOp carve(const Shape& shape) {
    return ShapeOp{.shape = shape, .combine = Combine::Subtract};
}

} // namespace

TEST_CASE("carving into the ground shows what lies behind the walls", "[surface][edit]") {
    const Box box = cell(0.0);
    const Patch before = patch_in(box);
    // A ball sunk into the ground, deep enough to reach the rock.
    const Vec3 centre = ((box.min + box.max) * 0.5) - (up * 1.0);
    const auto after = unwrap(
        apply_shape(before, carve(Sphere{.centre = centre, .radius = 4.0}), box, edge, layered));
    CHECK(solid_volume(after, box) < solid_volume(before, box));
    std::set<ws::mesh::MaterialId> shown;
    for (const auto& t : after.ground.triangles) {
        shown.insert(t.material);
    }
    CHECK(shown.contains(rock));
    CHECK(shown.contains(soil));
    CHECK_FALSE(shown.contains(std::numeric_limits<ws::mesh::MaterialId>::max()));
    CHECK_FALSE(shown.contains(std::numeric_limits<ws::mesh::MaterialId>::max() - 1));
}

TEST_CASE("adding fills only the box's share of a shape", "[surface][edit]") {
    const Box box = cell(0.0);
    const Patch before = patch_in(box);
    // A boulder on the ground, running past the box's side.
    const Vec3 on = ((box.min + box.max) * 0.5) + Vec3{.x = 7.0};
    const auto after = unwrap(apply_shape(
        before,
        ShapeOp{.shape = Capsule{.a = on, .b = on + Vec3{.x = 6.0, .z = 1.0}, .radius = 2.0},
                .combine = Combine::Add,
                .material = ore},
        box, edge, layered));
    CHECK(solid_volume(after, box) > solid_volume(before, box));
    const auto& m = after.ground;
    CHECK(std::ranges::any_of(m.triangles, [](const auto& t) { return t.material == ore; }));
    for (const Vec3& p : m.positions) {
        REQUIRE(p.x >= box.min.x);
        REQUIRE(p.x <= box.max.x);
    }
}

TEST_CASE("edits across a seam keep neighbours meeting exactly", "[surface][edit]") {
    const Box a = cell(0.0);
    const Box b = cell(16.0);
    Patch pa = patch_in(a);
    Patch pb = patch_in(b);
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
        pa = unwrap(apply_shape(pa, e, a, edge, layered));
        pb = unwrap(apply_shape(pb, e, b, edge, layered));
        const auto sa = on_plane(pa.ground, a.max.x);
        CHECK(sa.size() > 10);
        CHECK(sa == on_plane(pb.ground, a.max.x));
    }
}

TEST_CASE("the same edit makes the same patch", "[surface][edit]") {
    const Box box = cell(0.0);
    const Patch before = patch_in(box);
    const ShapeOp e = carve(Sphere{.centre = (box.min + box.max) * 0.5, .radius = 3.0});
    CHECK(unwrap(apply_shape(before, e, box, edge, layered)) ==
          unwrap(apply_shape(before, e, box, edge, layered)));
}

TEST_CASE("shapes that facets cannot make are refused", "[surface][edit]") {
    const Box box = cell(0.0);
    ShapeOp blended = carve(Sphere{.centre = (box.min + box.max) * 0.5, .radius = 3.0});
    blended.blend = 0.5;
    CHECK_FALSE(apply_shape(patch_in(box), blended, box, edge, layered));
    CHECK_FALSE(shape_solid(Sphere{.centre = {}, .radius = 1.0}, 0.0, rock));
    CHECK(unwrap(shape_solid(Sphere{.centre = {}, .radius = 1.0}, 0.1, rock)).mesh() ==
          unwrap(shape_solid(Sphere{.centre = {}, .radius = 1.0}, 0.1, rock)).mesh());
}
