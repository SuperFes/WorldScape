#include <ws/mesh/sheet.hpp>

#include <ws/dmath/math.hpp>
#include <ws/mesh/solid.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <functional>
#include <numbers>
#include <set>
#include <tuple>
#include <vector>

using Catch::Approx;
using ws::dmath::Vec3;
using ws::mesh::BoxBounds;
using ws::mesh::Triangle;
using ws::mesh::TriangleMesh;
using ws::testing::unwrap;

namespace {

constexpr ws::mesh::MaterialId ground = 3;
constexpr ws::mesh::MaterialId closing = 9;

// The graph of `height` over a square, facing up, solid beneath.
TriangleMesh height_field(double lo, double hi, int n,
                          const std::function<double(double, double)>& height) {
    TriangleMesh m;
    const double step = (hi - lo) / n;
    for (int j = 0; j <= n; ++j) {
        for (int i = 0; i <= n; ++i) {
            const double x = lo + (i * step);
            const double y = lo + (j * step);
            m.positions.push_back({.x = x, .y = y, .z = height(x, y)});
        }
    }
    const auto at = [&](int i, int j) { return static_cast<std::uint32_t>((j * (n + 1)) + i); };
    for (int j = 0; j < n; ++j) {
        for (int i = 0; i < n; ++i) {
            m.triangles.push_back(
                {.corners = {at(i, j), at(i + 1, j), at(i + 1, j + 1)}, .material = ground});
            m.triangles.push_back(
                {.corners = {at(i, j), at(i + 1, j + 1), at(i, j + 1)}, .material = ground});
        }
    }
    return m;
}

double wave(double x, double y) {
    return 1.0 + (0.4 * std::sin((1.7 * x) + 0.3)) + (0.3 * std::cos((2.3 * y) - (0.6 * x)));
}

double area(const TriangleMesh& m) {
    double a = 0.0;
    for (const Triangle& t : m.triangles) {
        const Vec3& p = m.positions[t.corners[0]];
        a += 0.5 * ws::dmath::length(ws::dmath::cross(m.positions[t.corners[1]] - p,
                                                      m.positions[t.corners[2]] - p));
    }
    return a;
}

using Point = std::tuple<double, double, double>;

std::set<Point> on_plane_x(const TriangleMesh& m, double x) {
    std::set<Point> out;
    for (const Vec3& p : m.positions) {
        if (p.x == x) {
            out.insert({p.x, p.y, p.z});
        }
    }
    return out;
}

// Corners lying beneath the wave.
ws::mesh::CornerMask below_wave(const BoxBounds& box) {
    ws::mesh::CornerMask mask = 0;
    for (unsigned k = 0; k < 8; ++k) {
        const Vec3 c = box.corner(k);
        if (c.z < wave(c.x, c.y)) {
            mask = static_cast<ws::mesh::CornerMask>(mask | (1U << k));
        }
    }
    return mask;
}

BoxBounds cell(int i, int j, int k) {
    const Vec3 min{.x = 0.5 * i, .y = 0.5 * j, .z = 0.2 + (0.5 * k)};
    return {.min = min, .max = min + Vec3{.x = 0.5, .y = 0.5, .z = 0.5}};
}

// A tube of air along x, its faces looking in.
TriangleMesh tunnel(double y, double z, double r, int around) {
    TriangleMesh m;
    for (const double x : {-1.0, 2.0}) {
        for (int k = 0; k < around; ++k) {
            const double a = 2.0 * std::numbers::pi * k / around;
            m.positions.push_back({.x = x, .y = y + (r * std::cos(a)), .z = z + (r * std::sin(a))});
        }
    }
    const auto n = static_cast<std::uint32_t>(around);
    for (std::uint32_t k = 0; k < n; ++k) {
        const std::uint32_t a = k;
        const std::uint32_t b = (k + 1) % n;
        m.triangles.push_back({.corners = {a, b + n, b}, .material = ground});
        m.triangles.push_back({.corners = {a, a + n, b + n}, .material = ground});
    }
    return m;
}

TriangleMesh merged(const TriangleMesh& a, const TriangleMesh& b) {
    TriangleMesh out = a;
    const auto base = static_cast<std::uint32_t>(a.positions.size());
    out.positions.insert(out.positions.end(), b.positions.begin(), b.positions.end());
    for (Triangle t : b.triangles) {
        for (std::uint32_t& c : t.corners) {
            c += base;
        }
        out.triangles.push_back(t);
    }
    return out;
}

} // namespace

TEST_CASE("boxes cut a surface into pieces that add up and meet exactly", "[mesh][sheet]") {
    const TriangleMesh surface = height_field(-0.5, 2.5, 37, wave);
    const BoxBounds whole{.min = {.x = 0.0, .y = 0.0, .z = 0.2},
                          .max = {.x = 2.0, .y = 2.0, .z = 2.2}};
    double pieces = 0.0;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            for (int k = 0; k < 4; ++k) {
                pieces += area(ws::mesh::clip_to_box(surface, cell(i, j, k)));
            }
        }
    }
    CHECK(pieces == Approx(area(ws::mesh::clip_to_box(surface, whole))).epsilon(1e-12));

    for (int k = 0; k < 4; ++k) {
        const auto a = on_plane_x(ws::mesh::clip_to_box(surface, cell(1, 2, k)), 1.0);
        const auto b = on_plane_x(ws::mesh::clip_to_box(surface, cell(2, 2, k)), 1.0);
        CHECK(a == b);
    }
    CHECK(on_plane_x(ws::mesh::clip_to_box(surface, cell(1, 2, 1)), 1.0).size() > 5);
}

TEST_CASE("a face in a box's side belongs to the box it faces out of", "[mesh][sheet]") {
    const TriangleMesh flat = height_field(-1.0, 2.0, 3, [](double, double) { return 0.5; });
    const BoxBounds below{.min = {.x = 0, .y = 0, .z = 0}, .max = {.x = 1, .y = 1, .z = 0.5}};
    const BoxBounds above{.min = {.x = 0, .y = 0, .z = 0.5}, .max = {.x = 1, .y = 1, .z = 1}};
    CHECK(area(ws::mesh::clip_to_box(flat, below)) == Approx(1.0));
    CHECK(ws::mesh::clip_to_box(flat, above).triangles.empty());
}

TEST_CASE("a sheet closed in its box holds the volume beneath it", "[mesh][sheet]") {
    const TriangleMesh flat = height_field(-1.0, 2.0, 3, [](double, double) { return 0.3; });
    const BoxBounds unit{.min = {}, .max = {.x = 1, .y = 1, .z = 1}};
    const TriangleMesh sheet = ws::mesh::clip_to_box(flat, unit);
    const TriangleMesh closed = unwrap(ws::mesh::close_in_box(sheet, unit, 0x0F, closing));
    REQUIRE(ws::mesh::is_closed(closed));
    CHECK(ws::mesh::signed_volume(closed) == Approx(0.3));
    CHECK_FALSE(ws::mesh::close_in_box(sheet, unit, 0xF0, closing));
    CHECK_FALSE(ws::mesh::close_in_box(sheet, unit, 0x0E, closing));

    const TriangleMesh none;
    CHECK(unwrap(ws::mesh::close_in_box(none, unit, 0, closing)).triangles.empty());
    CHECK(ws::mesh::signed_volume(unwrap(ws::mesh::close_in_box(none, unit, 0xFF, closing))) ==
          Approx(1.0));
    CHECK_FALSE(ws::mesh::close_in_box(none, unit, 0x01, closing));
}

TEST_CASE("boxes' shares of the volume add up to the whole", "[mesh][sheet]") {
    const TriangleMesh surface = height_field(-0.5, 2.5, 37, wave);
    const BoxBounds whole{.min = {.x = 0.0, .y = 0.0, .z = 0.2},
                          .max = {.x = 2.0, .y = 2.0, .z = 2.2}};
    const double expected = ws::mesh::signed_volume(unwrap(ws::mesh::close_in_box(
        ws::mesh::clip_to_box(surface, whole), whole, below_wave(whole), closing)));
    double pieces = 0.0;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            for (int k = 0; k < 4; ++k) {
                const BoxBounds b = cell(i, j, k);
                const TriangleMesh closed = unwrap(ws::mesh::close_in_box(
                    ws::mesh::clip_to_box(surface, b), b, below_wave(b), closing));
                REQUIRE((closed.triangles.empty() || ws::mesh::is_closed(closed)));
                pieces += ws::mesh::signed_volume(closed);
            }
        }
    }
    CHECK(expected > 3.0);
    CHECK(pieces == Approx(expected).epsilon(1e-9));
}

TEST_CASE("a tunnel through a box leaves holes in the sides it crosses", "[mesh][sheet]") {
    constexpr int around = 12;
    constexpr double r = 0.2;
    const TriangleMesh surface =
        merged(height_field(-1.0, 2.0, 3, [](double, double) { return 0.8; }),
               tunnel(0.5, 0.4, r, around));
    const BoxBounds unit{.min = {}, .max = {.x = 1, .y = 1, .z = 1}};
    const TriangleMesh closed =
        unwrap(ws::mesh::close_in_box(ws::mesh::clip_to_box(surface, unit), unit, 0x0F, closing));
    REQUIRE(ws::mesh::is_closed(closed));
    const double bore = 0.5 * around * r * r * std::sin(2.0 * std::numbers::pi / around);
    CHECK(ws::mesh::signed_volume(closed) == Approx(0.8 - bore));
    CHECK(unwrap(ws::mesh::Solid::from_mesh(closed)).volume() == Approx(0.8 - bore));
}

TEST_CASE("opening a closed sheet gives back the sheet and its corners", "[mesh][sheet]") {
    const TriangleMesh surface = height_field(-0.5, 2.5, 37, wave);
    const BoxBounds b = cell(1, 2, 1);
    const TriangleMesh sheet = ws::mesh::clip_to_box(surface, b);
    REQUIRE_FALSE(sheet.triangles.empty());
    const auto mask = below_wave(b);
    const auto opened = unwrap(
        ws::mesh::open_in_box(unwrap(ws::mesh::close_in_box(sheet, b, mask, closing)), b, closing));
    CHECK(opened.inside == mask);
    CHECK(ws::mesh::canonical(opened.sheet) == ws::mesh::canonical(sheet));
}

TEST_CASE("a carving's walls cut at a side stay on it", "[mesh][sheet]") {
    const TriangleMesh surface = height_field(-0.5, 2.5, 37, wave);
    const BoxBounds a = cell(1, 2, 1);
    const BoxBounds b = cell(2, 2, 1);
    const auto ball = unwrap(ws::mesh::Solid::sphere(
        {.x = 1.03, .y = 1.27, .z = wave(1.03, 1.27) - 0.05}, 0.21, 40, ground));
    std::set<Point> seams;
    for (const BoxBounds& box : {a, b}) {
        const auto closed = unwrap(ws::mesh::close_in_box(ws::mesh::clip_to_box(surface, box), box,
                                                          below_wave(box), closing));
        const auto carved = unwrap(unwrap(ws::mesh::Solid::from_mesh(closed)).subtracted(ball));
        const auto opened = unwrap(ws::mesh::open_in_box(carved.mesh(), box, closing));
        const auto seam = on_plane_x(opened.sheet, 1.0);
        CHECK(seam.size() > on_plane_x(ws::mesh::clip_to_box(surface, box), 1.0).size());
        if (seams.empty()) {
            seams = seam;
        } else {
            CHECK(seam == seams);
        }
        // Closes again just as it was.
        CHECK(ws::mesh::close_in_box(opened.sheet, box, opened.inside, closing));
    }
}
