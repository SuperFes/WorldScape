#include <ws/surface/export.hpp>

#include <ws/dmath/math.hpp>
#include <ws/surface/patch.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <format>
#include <string>
#include <vector>

using namespace ws::surface;
using namespace ws::model;
using ws::geodesic::Lattice;
using ws::testing::unwrap;

namespace {

constexpr ws::mesh::MaterialId cap = 0;
constexpr double radius = 1000.0;
const Vec3 up = ws::dmath::normalized({.x = 0.1, .y = 0.15, .z = 1.0});

Box cell(double dx) {
    const Vec3 c = up * radius;
    const Vec3 at{.x = std::floor(c.x) + dx, .y = std::floor(c.y), .z = std::floor(c.z) - 8.0};
    return Box{.min = at, .max = at + Vec3{.x = 16.0, .y = 16.0, .z = 16.0}};
}

ws::mesh::TriangleMesh patch_in(const Box& box) {
    const std::vector<Operation> ops{ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                                             .combine = Combine::Add,
                                             .material = 1},
                                     Displace{.seed = 5,
                                              .anchor = Anchor::Surface,
                                              .pattern = Pattern::Rolling,
                                              .amplitude = 3.0,
                                              .wavelength = 60.0,
                                              .octaves = 4,
                                              .gain = 0.5,
                                              .reference_radius = radius}};
    const Lattice lattice = unwrap(Lattice::create(Lattice::level_for(0.5 / radius)));
    const Evaluator field(
        ops, Sector{.axis = up, .cone = 0.1, .radii = {.lo = 900.0, .hi = 1100.0}}, 0.5);
    return unwrap(ground_in_box(field, lattice, box, cap)).mesh();
}

Colour grey(ws::mesh::MaterialId /*material*/) {
    return {128, 128, 128};
}

std::size_t shown(const ws::mesh::TriangleMesh& m) {
    std::size_t n = 0;
    for (const auto& t : m.triangles) {
        n += t.material != cap ? 1 : 0;
    }
    return n;
}

// The header's text, up to and including its end.
std::string header_of(const std::vector<std::byte>& ply) {
    std::string text;
    for (const std::byte b : ply) {
        text.push_back(static_cast<char>(b));
        if (text.ends_with("end_header\n")) {
            break;
        }
    }
    return text;
}

} // namespace

TEST_CASE("neighbouring patches export as one surface", "[surface][export]") {
    const std::vector<ws::mesh::TriangleMesh> patches{patch_in(cell(0.0)), patch_in(cell(16.0))};
    const auto out = unwrap(export_ply(patches, up * radius, cap, grey));
    CHECK(out.triangles == shown(patches[0]) + shown(patches[1]));
    // The seam's vertices are shared.
    CHECK(out.joined > 10);
    const std::string header = header_of(out.ply);
    CHECK(header.starts_with("ply\nformat binary_little_endian 1.0\n"));
    CHECK(header.contains(std::format("element vertex {}\n", out.vertices)));
    CHECK(header.contains(std::format("element face {}\n", out.triangles)));
    CHECK(out.ply.size() == header.size() + (out.vertices * 15) + (out.triangles * 13));
    // Laid out about the origin, up along z: no vertex far from it.
    for (std::size_t v = 0; v < out.vertices; ++v) {
        const std::size_t at = header.size() + (v * 15);
        std::array<float, 3> p{};
        for (std::size_t k = 0; k < 3; ++k) {
            std::uint32_t bits = 0;
            for (std::size_t b = 4; b-- > 0;) {
                bits = (bits << 8U) | std::to_integer<std::uint32_t>(out.ply.at(at + (4 * k) + b));
            }
            p.at(k) = std::bit_cast<float>(bits);
        }
        REQUIRE(std::abs(p[0]) < 40.0F);
        REQUIRE(std::abs(p[1]) < 40.0F);
        REQUIRE(std::abs(p[2]) < 20.0F);
    }
}

TEST_CASE("an export needs an origin away from the centre", "[surface][export]") {
    CHECK_FALSE(export_ply({}, {}, cap, grey));
    const auto empty = unwrap(export_ply({}, up, cap, grey));
    CHECK(empty.vertices == 0);
    CHECK(empty.triangles == 0);
}
