#include <ws/mesh/triangle_mesh.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <limits>
#include <ranges>

namespace {

using ws::dmath::Vec3;
using ws::mesh::Triangle;
using ws::mesh::TriangleMesh;

// Unit tetrahedron, faces wound outward.
TriangleMesh tetrahedron() {
    return TriangleMesh{.positions = {Vec3{.x = 0, .y = 0, .z = 0}, Vec3{.x = 1, .y = 0, .z = 0},
                                      Vec3{.x = 0, .y = 1, .z = 0}, Vec3{.x = 0, .y = 0, .z = 1}},
                        .triangles = {Triangle{.corners = {0, 2, 1}, .material = 1},
                                      Triangle{.corners = {0, 1, 3}, .material = 2},
                                      Triangle{.corners = {0, 3, 2}, .material = 3},
                                      Triangle{.corners = {1, 2, 3}, .material = 4}}};
}

} // namespace

TEST_CASE("validate rejects broken meshes", "[mesh]") {
    CHECK(ws::mesh::validate(tetrahedron()));

    auto out_of_range = tetrahedron();
    out_of_range.triangles[0].corners[1] = 9;
    CHECK_FALSE(ws::mesh::validate(out_of_range));

    auto repeated = tetrahedron();
    repeated.triangles[0].corners = {1, 1, 2};
    CHECK_FALSE(ws::mesh::validate(repeated));

    auto not_finite = tetrahedron();
    not_finite.positions[2].y = std::numeric_limits<double>::quiet_NaN();
    CHECK_FALSE(ws::mesh::validate(not_finite));
}

TEST_CASE("is_closed needs every edge paired the opposite way", "[mesh]") {
    CHECK(ws::mesh::is_closed(tetrahedron()));

    auto open = tetrahedron();
    open.triangles.pop_back();
    CHECK_FALSE(ws::mesh::is_closed(open));

    auto flipped = tetrahedron();
    std::swap(flipped.triangles[3].corners[1], flipped.triangles[3].corners[2]);
    CHECK_FALSE(ws::mesh::is_closed(flipped));

    CHECK_FALSE(ws::mesh::is_closed(TriangleMesh{}));
}

TEST_CASE("signed_volume is positive for outward faces", "[mesh]") {
    CHECK(ws::mesh::signed_volume(tetrahedron()) == Catch::Approx(1.0 / 6.0));

    auto inside_out = tetrahedron();
    for (Triangle& t : inside_out.triangles) {
        std::swap(t.corners[1], t.corners[2]);
    }
    CHECK(ws::mesh::signed_volume(inside_out) == Catch::Approx(-1.0 / 6.0));
}

TEST_CASE("canonical ignores vertex and triangle order", "[mesh]") {
    const TriangleMesh original = tetrahedron();

    // Same surface, vertices reversed, triangles reversed and each started at another corner.
    TriangleMesh shuffled;
    shuffled.positions.assign(original.positions.rbegin(), original.positions.rend());
    for (const Triangle& t : std::views::reverse(original.triangles)) {
        const auto& c = t.corners;
        shuffled.triangles.push_back(
            Triangle{.corners = {3 - c[1], 3 - c[2], 3 - c[0]}, .material = t.material});
    }
    REQUIRE(shuffled != original);
    CHECK(ws::mesh::canonical(shuffled) == ws::mesh::canonical(original));

    const TriangleMesh c = ws::mesh::canonical(original);
    CHECK(ws::mesh::is_closed(c));
    CHECK(ws::mesh::signed_volume(c) == Catch::Approx(1.0 / 6.0));
    CHECK(std::ranges::is_sorted(c.triangles, {}, &Triangle::corners));
}

TEST_CASE("canonical drops unreferenced vertices", "[mesh]") {
    auto mesh = tetrahedron();
    mesh.positions.push_back(Vec3{.x = 5, .y = 5, .z = 5});
    CHECK(ws::mesh::canonical(mesh).positions.size() == 4);
}
