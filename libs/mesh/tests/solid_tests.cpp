#include <ws/mesh/solid.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <limits>
#include <numbers>
#include <set>
#include <thread>
#include <tuple>
#include <vector>

namespace {

using ws::dmath::Vec3;
using ws::mesh::MaterialId;
using ws::mesh::Solid;
using ws::mesh::TriangleMesh;
using ws::testing::unwrap;

constexpr MaterialId rock = 3;
constexpr MaterialId soil = 7;
constexpr MaterialId ore = 11;
constexpr MaterialId cut = 11;

Solid cube(const Vec3& min, const Vec3& max, MaterialId material = rock) {
    return unwrap(Solid::box(min, max, material));
}

Solid ball(const Vec3& center, double radius, MaterialId material = soil) {
    return unwrap(Solid::sphere(center, radius, 32, material));
}

std::set<std::tuple<double, double, double>> positions_on_plane(const TriangleMesh& mesh,
                                                                double z) {
    std::set<std::tuple<double, double, double>> out;
    for (const Vec3& p : mesh.positions) {
        if (p.z == z) {
            out.emplace(p.x, p.y, p.z);
        }
    }
    return out;
}

std::set<MaterialId> materials(const TriangleMesh& mesh) {
    std::set<MaterialId> out;
    for (const auto& t : mesh.triangles) {
        out.insert(t.material);
    }
    return out;
}

void check_sound(const Solid& solid) {
    const TriangleMesh mesh = solid.mesh();
    CHECK(ws::mesh::is_closed(mesh));
    CHECK(ws::mesh::signed_volume(mesh) == Catch::Approx(solid.volume()).epsilon(1e-9));
}

} // namespace

TEST_CASE("an empty solid has no triangles", "[mesh][solid]") {
    const Solid nothing;
    CHECK(nothing.empty());
    CHECK(nothing.triangle_count() == 0);
    CHECK(nothing.mesh().triangles.empty());
}

TEST_CASE("primitives are closed and keep their material", "[mesh][solid]") {
    const Solid box = cube({.x = 1, .y = 2, .z = 3}, {.x = 3, .y = 5, .z = 7});
    CHECK(box.volume() == Catch::Approx(2.0 * 3.0 * 4.0));
    check_sound(box);
    CHECK(materials(box.mesh()) == std::set<MaterialId>{rock});

    const Solid sphere = ball({.x = 0, .y = 0, .z = 0}, 2.0);
    // Inscribed, so a little under the exact volume.
    const double exact = 4.0 / 3.0 * std::numbers::pi * 8.0;
    CHECK(sphere.volume() < exact);
    CHECK(sphere.volume() > exact * 0.95);
    check_sound(sphere);
    CHECK(materials(sphere.mesh()) == std::set<MaterialId>{soil});
}

TEST_CASE("a capsule is the hull of the balls at its ends", "[mesh][solid]") {
    const Vec3 a{.x = 6371000.0, .y = 12.0, .z = -3.0};
    const Vec3 b = a + Vec3{.x = 3.0, .y = 4.0};
    const Solid capsule = unwrap(Solid::capsule(a, b, 1.5, 48, ore));
    check_sound(capsule);
    CHECK(materials(capsule.mesh()) == std::set<MaterialId>{ore});
    // A cylinder 5 m long with a ball's worth of ends, inscribed so a little under.
    const double exact = std::numbers::pi * 1.5 * 1.5 * (5.0 + (4.0 / 3.0 * 1.5));
    CHECK(capsule.volume() < exact);
    CHECK(capsule.volume() > exact * 0.98);
    // Coinciding ends make a ball.
    CHECK(unwrap(Solid::capsule(a, a, 1.5, 48, ore)).volume() ==
          Catch::Approx(unwrap(Solid::sphere(a, 1.5, 48, ore)).volume()));
    // The same capsule twice is the same mesh.
    CHECK(unwrap(Solid::capsule(a, b, 1.5, 48, ore)).mesh() == capsule.mesh());
    CHECK_FALSE(Solid::capsule(a, b, 0.0, 48, ore));
    CHECK_FALSE(Solid::capsule(a, b, 1.0, 3, ore));
}

TEST_CASE("primitives reject degenerate input", "[mesh][solid]") {
    CHECK_FALSE(Solid::box({.x = 0, .y = 0, .z = 0}, {.x = 1, .y = 0, .z = 1}, rock));
    CHECK_FALSE(Solid::box({.x = 0, .y = 0, .z = 0},
                           {.x = std::numeric_limits<double>::quiet_NaN(), .y = 1, .z = 1}, rock));
    CHECK_FALSE(Solid::sphere({.x = 0, .y = 0, .z = 0}, 0.0, 32, rock));
    CHECK_FALSE(Solid::sphere({.x = 0, .y = 0, .z = 0}, 1.0, 2, rock));
}

TEST_CASE("from_mesh rejects open meshes", "[mesh][solid]") {
    TriangleMesh open = cube({.x = 0, .y = 0, .z = 0}, {.x = 1, .y = 1, .z = 1}).mesh();
    open.triangles.pop_back();
    CHECK_FALSE(Solid::from_mesh(open));
}

TEST_CASE("booleans give closed solids with both materials", "[mesh][solid]") {
    const Solid box = cube({.x = -1, .y = -1, .z = -1}, {.x = 1, .y = 1, .z = 1});
    const Solid sphere = ball({.x = 1, .y = 1, .z = 1}, 1.0);

    const Solid dug = unwrap(box.subtracted(sphere));
    check_sound(dug);
    CHECK(dug.volume() < box.volume());
    CHECK(materials(dug.mesh()) == std::set<MaterialId>{rock, soil});

    const Solid built = unwrap(box.united(sphere));
    check_sound(built);
    CHECK(built.volume() > box.volume());

    const Solid common = unwrap(box.intersected(sphere));
    check_sound(common);
    CHECK(built.volume() + common.volume() ==
          Catch::Approx(box.volume() + sphere.volume()).epsilon(1e-9));
    CHECK(dug.volume() + common.volume() == Catch::Approx(box.volume()).epsilon(1e-9));
}

TEST_CASE("cutting a solid away entirely leaves it empty", "[mesh][solid]") {
    const Solid small = cube({.x = 0, .y = 0, .z = 0}, {.x = 1, .y = 1, .z = 1});
    const Solid big = cube({.x = -1, .y = -1, .z = -1}, {.x = 2, .y = 2, .z = 2});
    CHECK(unwrap(small.subtracted(big)).empty());
}

TEST_CASE("split halves are closed and share the cut exactly", "[mesh][solid]") {
    const Solid box = cube({.x = -1, .y = -1, .z = -1}, {.x = 1, .y = 1, .z = 1});
    const Solid shape = unwrap(box.subtracted(ball({.x = 0.3, .y = -0.2, .z = 0.1}, 0.7)));

    constexpr double height = 0.25;
    const auto halves =
        unwrap(shape.split({.normal = {.x = 0, .y = 0, .z = 2}, .offset = 2 * height}, cut));
    check_sound(halves.front);
    check_sound(halves.back);
    CHECK(halves.front.volume() + halves.back.volume() ==
          Catch::Approx(shape.volume()).epsilon(1e-9));

    const TriangleMesh front = halves.front.mesh();
    const TriangleMesh back = halves.back.mesh();
    for (const Vec3& p : front.positions) {
        CHECK(p.z >= height);
    }
    for (const Vec3& p : back.positions) {
        CHECK(p.z <= height);
    }
    // Bit-identical seam: the halves meet with no gap however they are stored.
    const auto seam = positions_on_plane(front, height);
    CHECK(seam.size() > 8);
    CHECK(seam == positions_on_plane(back, height));

    CHECK(materials(front).contains(cut));
    CHECK(materials(back).contains(cut));
    CHECK_FALSE(materials(shape.mesh()).contains(cut));
}

TEST_CASE("split rejects a degenerate plane", "[mesh][solid]") {
    const Solid box = cube({.x = 0, .y = 0, .z = 0}, {.x = 1, .y = 1, .z = 1});
    CHECK_FALSE(box.split({.normal = {.x = 0, .y = 0, .z = 0}, .offset = 0}, cut));
}

TEST_CASE("a solid far from the origin keeps fine detail", "[mesh][solid]") {
    // Planet-scale offset with centimetre features.
    const Vec3 far{.x = 12'500.0, .y = -3'000.0, .z = 700.0};
    const Vec3 near_corner{.x = far.x + 0.04, .y = far.y + 0.04, .z = far.z + 0.04};
    const Solid box = cube(far, {.x = far.x + 0.1, .y = far.y + 0.1, .z = far.z + 0.1});
    const Solid notch = cube({.x = far.x - 1, .y = far.y - 1, .z = far.z - 1}, near_corner);
    const Solid dug = unwrap(box.subtracted(notch));
    check_sound(dug);
    CHECK(dug.volume() == Catch::Approx((0.1 * 0.1 * 0.1) - (0.04 * 0.04 * 0.04)).epsilon(1e-6));
}

TEST_CASE("booleans are deterministic", "[mesh][solid]") {
    const auto build = [] {
        const Solid box = cube({.x = -1, .y = -1, .z = -1}, {.x = 1, .y = 1, .z = 1});
        const Solid dug = unwrap(box.subtracted(ball({.x = 0.5, .y = 0.5, .z = 0.5}, 0.8)));
        return unwrap(dug.united(ball({.x = -0.9, .y = 0, .z = 0}, 0.4, rock))).mesh();
    };
    const TriangleMesh first = build();
    // Unrelated work in between shifts Manifold's internal mesh numbering.
    std::ignore = build();
    CHECK(build() == first);
}

TEST_CASE("solids can be shared across threads", "[mesh][solid]") {
    const Solid shared = unwrap(cube({.x = -1, .y = -1, .z = -1}, {.x = 1, .y = 1, .z = 1})
                                    .subtracted(ball({.x = 0, .y = 0, .z = 1}, 0.6)));
    const TriangleMesh expected =
        unwrap(shared.subtracted(ball({.x = 0, .y = 1, .z = 0}, 0.5))).mesh();

    std::vector<TriangleMesh> results(4);
    {
        std::vector<std::jthread> workers;
        workers.reserve(results.size());
        for (TriangleMesh& slot : results) {
            workers.emplace_back([&shared, &slot] {
                slot = unwrap(shared.subtracted(ball({.x = 0, .y = 1, .z = 0}, 0.5))).mesh();
            });
        }
    }
    for (const TriangleMesh& mesh : results) {
        CHECK(mesh == expected);
    }
}
