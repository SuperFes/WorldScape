#include <ws/surface/patch.hpp>

#include <ws/dmath/math.hpp>
#include <ws/mesh/triangle_mesh.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <set>
#include <tuple>
#include <vector>

using namespace ws::surface;
using namespace ws::model;
using Catch::Approx;
using ws::geodesic::Lattice;
using ws::testing::unwrap;

namespace {

constexpr ws::mesh::MaterialId rock = 1;
constexpr ws::mesh::MaterialId soil = 2;
constexpr ws::mesh::MaterialId closing = 999;
constexpr double radius = 1000.0;
constexpr Interval ground_range{.lo = radius - 100.0, .hi = radius + 100.0};

Operation planet() {
    return ShapeOp{
        .shape = Sphere{.centre = {}, .radius = radius}, .combine = Combine::Add, .material = rock};
}

Operation hills() {
    return Displace{.seed = 5,
                    .anchor = Anchor::Surface,
                    .pattern = Pattern::Rolling,
                    .amplitude = 6.0,
                    .wavelength = 60.0,
                    .octaves = 5,
                    .gain = 0.5,
                    .reference_radius = radius};
}

Operation topsoil() {
    return SurfacePaint{.loop = nullptr,
                        .material = soil,
                        .depth = 1.0,
                        .reference_radius = radius,
                        .band = 100.0,
                        .seed = 3,
                        .wavelength = 10.0,
                        .octaves = 3};
}

// A lattice about a metre apart on the planet.
Lattice metre_lattice() {
    return unwrap(Lattice::create(Lattice::level_for(1.0 / radius)));
}

Evaluator field_over(const std::vector<Operation>& ops, const Vec3& axis, double cone) {
    return Evaluator(ops, Sector{.axis = axis, .cone = cone, .radii = ground_range}, 1.0);
}

// A cube of `edge` metres whose top face's middle lies on the ground's level along `direction`.
Box cube_at(const Vec3& direction, double edge, double height) {
    const Vec3 c = ws::dmath::normalized(direction) * (radius + height);
    const Vec3 at{.x = std::floor(c.x), .y = std::floor(c.y), .z = std::floor(c.z)};
    const Vec3 half{.x = edge / 2, .y = edge / 2, .z = edge / 2};
    return Box{.min = at - half, .max = at + half};
}

// Volume of the box inside the ball of `radius`, by columns along z.
double ball_in_box(const Box& b) {
    constexpr int n = 600;
    const double dx = (b.max.x - b.min.x) / n;
    const double dy = (b.max.y - b.min.y) / n;
    double v = 0.0;
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            const double x = b.min.x + ((i + 0.5) * dx);
            const double y = b.min.y + ((j + 0.5) * dy);
            const double reach = (radius * radius) - (x * x) - (y * y);
            if (reach <= 0.0) {
                continue;
            }
            const double h = std::sqrt(reach);
            const double lo = std::max(b.min.z, -h);
            const double hi = std::min(b.max.z, h);
            v += std::max(0.0, hi - lo) * dx * dy;
        }
    }
    return v;
}

using Point = std::tuple<double, double, double>;

// Vertices of the ground on the plane x = `at`.
std::set<Point> on_plane(const ws::mesh::TriangleMesh& m, double at) {
    std::set<Point> out;
    for (const auto& p : m.positions) {
        if (p.x == at) {
            out.insert({p.x, p.y, p.z});
        }
    }
    return out;
}

// The box's share of the solid ground beneath the patch.
double solid_volume(const Patch& patch, const Box& box) {
    const auto closed =
        unwrap(ws::mesh::close_in_box(patch.ground, bounds_of(box), patch.solid_corners, closing));
    if (!closed.triangles.empty()) {
        REQUIRE(ws::mesh::is_closed(closed));
    }
    return ws::mesh::signed_volume(closed);
}

} // namespace

TEST_CASE("the ground of a ball in a box is the ball's share of it", "[surface][patch]") {
    const std::vector<Operation> ops{planet()};
    const Lattice lattice = metre_lattice();
    for (const Vec3 d : {Vec3{.z = 1.0}, Vec3{.x = 0.6, .y = -0.3, .z = 0.5}}) {
        const Evaluator field = field_over(ops, d, 0.1);
        const Box box = cube_at(d, 16.0, 0.0);
        const Patch patch = unwrap(ground_in_box(field, lattice, box));
        // The ground crosses the box's sides, so the corners under it are solid, those above not.
        CHECK(patch.solid_corners != 0);
        CHECK(patch.solid_corners != 0xFF);
        CHECK(solid_volume(patch, box) == Approx(ball_in_box(box)).epsilon(1e-4));
    }
}

TEST_CASE("boxes clear of the ground hold nothing or all solid", "[surface][patch]") {
    const std::vector<Operation> ops{planet(), hills()};
    const Lattice lattice = metre_lattice();
    const Vec3 d{.x = 0.2, .y = 0.9, .z = 0.1};
    const Evaluator field = field_over(ops, d, 0.1);
    CHECK(unwrap(ground_in_box(field, lattice, cube_at(d, 8.0, 40.0))) == Patch{});
    const Box deep = cube_at(d, 8.0, -40.0);
    const Patch full = unwrap(ground_in_box(field, lattice, deep));
    CHECK(full.ground.triangles.empty());
    CHECK(full.solid_corners == 0xFF);
    CHECK(solid_volume(full, deep) == Approx(512.0));
}

TEST_CASE("neighbouring boxes meet on exactly the same ground", "[surface][patch]") {
    const std::vector<Operation> ops{planet(), hills()};
    const Lattice lattice = metre_lattice();
    const Vec3 d = ws::dmath::normalized({.x = 0.1, .y = 0.15, .z = 1.0});
    const Box a = cube_at(d, 16.0, 0.0);
    Box b = a;
    b.min.x = a.max.x;
    b.max.x = a.max.x + 16.0;
    b.min.z = a.min.z + 3.0;
    b.max.z = a.max.z + 3.0;
    // Made ready over different regions, as neighbours generally are.
    const auto ma = unwrap(ground_in_box(field_over(ops, d, 0.05), lattice, a)).ground;
    const auto mb =
        unwrap(ground_in_box(field_over(ops, ws::dmath::normalized({.x = 0.12, .z = 1.0}), 0.08),
                             lattice, b))
            .ground;
    const auto sa = on_plane(ma, a.max.x);
    const auto sb = on_plane(mb, a.max.x);
    // Only where the boxes overlap on that plane can both show the ground.
    std::set<Point> overlap_a;
    std::set<Point> overlap_b;
    const auto inside = [&](const Point& p) {
        return std::get<2>(p) >= b.min.z && std::get<2>(p) <= a.max.z;
    };
    std::ranges::copy_if(sa, std::inserter(overlap_a, overlap_a.end()), inside);
    std::ranges::copy_if(sb, std::inserter(overlap_b, overlap_b.end()), inside);
    CHECK(overlap_a.size() > 10);
    CHECK(overlap_a == overlap_b);
}

TEST_CASE("the ground shows the material painted on it", "[surface][patch]") {
    const std::vector<Operation> ops{planet(), hills(), topsoil()};
    const Lattice lattice = metre_lattice();
    const Vec3 d{.x = -0.4, .y = 0.2, .z = 0.9};
    const auto m =
        unwrap(ground_in_box(field_over(ops, d, 0.1), lattice, cube_at(d, 16.0, 0.0))).ground;
    for (const auto& t : m.triangles) {
        CHECK(t.material == soil);
    }
    CHECK(m.triangles.size() > 100);
}

TEST_CASE("ground that is no height field cannot be stood on a lattice", "[surface][patch]") {
    std::vector<Operation> ops{planet(), hills()};
    const Vec3 d{.z = 1.0};
    ops.emplace_back(ShapeOp{.shape = Sphere{.centre = d * (radius + 2.0), .radius = 3.0},
                             .combine = Combine::Add,
                             .material = rock});
    const Lattice lattice = metre_lattice();
    CHECK_FALSE(ground_in_box(field_over(ops, d, 0.1), lattice, cube_at(d, 16.0, 0.0)));
    // Nor can a box around the centre.
    CHECK_FALSE(
        ground_in_box(field_over(ops, d, 0.1), lattice,
                      Box{.min = {.x = -1, .y = -1, .z = -1}, .max = {.x = 1, .y = 1, .z = 1}}));
}
