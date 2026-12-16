#include <ws/model/operation_codec.hpp>

#include "support/loops.hpp"

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <variant>
#include <vector>

using namespace ws::model;
using ws::testing::unwrap;

namespace {

std::vector<Operation> samples() {
    return {
        ShapeOp{.shape = Sphere{.centre = {.x = 1.5, .y = -2.25, .z = 1e6}, .radius = 6371000.0},
                .combine = Combine::Add,
                .blend = 0.0,
                .material = 7},
        ShapeOp{.shape = Capsule{.a = {.x = 0.1, .y = 0.2, .z = 0.3},
                                 .b = {.x = -4.0, .y = 5.0, .z = 1.0 / 3.0},
                                 .radius = 0.75},
                .combine = Combine::Subtract,
                .blend = 2.5},
        ShapeOp{.shape = Sphere{.centre = {}, .radius = 3.0}, .combine = Combine::Intersect},
        Displace{.seed = 0xfedcba9876543210ULL,
                 .anchor = Anchor::Volume,
                 .pattern = Pattern::Ridged,
                 .amplitude = 12.0,
                 .wavelength = 0.1,
                 .octaves = 32,
                 .gain = 0.55,
                 .reference_radius = 12500.0,
                 .ramp = {{.height = -50.0, .scale = 0.25}, {.height = 100.0, .scale = 1.0}}},
        Displace{.seed = 3,
                 .amplitude = 1.0,
                 .wavelength = 2.0,
                 .reference_radius = 4.0,
                 .warp = {.seed = 0x0fed'cba9'8765'4321ULL,
                          .amplitude = 0.75,
                          .wavelength = 4.0,
                          .octaves = 3}},
        Paint{.shape = Capsule{.a = {}, .b = {.x = 1, .y = 1, .z = 1}, .radius = 0.5},
              .material = 65535},
        Uplift{.loop = test::ring({.x = 0.3, .y = -0.2, .z = 1.0}, 0.05, 9, 17.5),
               .height = -123.25,
               .reference_radius = 12500.0,
               .band = 1000.0,
               .warp = {.seed = 0x1234'5678'9abc'def0ULL,
                        .amplitude = 55.5,
                        .wavelength = 880.0,
                        .octaves = 13}},
        SurfacePaint{.loop = test::ring({.x = -0.4, .y = 0.1, .z = 1.0}, 0.2, 6, 40.0),
                     .material = 12,
                     .depth = 2.5,
                     .reference_radius = 12500.0,
                     .band = 1500.0,
                     .seed = 0x0123456789abcdefULL,
                     .wavelength = 80.0,
                     .octaves = 9},
        SurfacePaint{
            .loop = nullptr, .material = 3, .depth = 0.0, .reference_radius = 50.0, .band = 5.0},
        SurfacePaint{.loop = nullptr,
                     .course = std::make_shared<const SurfacePath>(
                         SurfacePath::create({{.direction = {.z = 1.0}, .width = 3.0},
                                              {.direction = {.x = 0.6, .z = 0.8}, .width = 4.5}})
                             .value()),
                     .material = 9,
                     .depth = 1.0,
                     .reference_radius = 12500.0,
                     .band = 900.0,
                     .seed = 5,
                     .wavelength = 30.0,
                     .octaves = 7},
        test::valley({{.x = 0.2, .y = 0.1, .z = 1.0}, {.x = 0.25, .z = 1.0}, {.x = 0.3, .z = 0.9}},
                     {.width = 40.0,
                      .floor = 3.5,
                      .rise = 120.25,
                      .bed_from = 12400.0,
                      .bed_to = 12350.0,
                      .reference_radius = 12500.0,
                      .top_radius = 13000.0}),
        test::hollow({{.x = -0.2, .y = 0.1, .z = 1.0}, {.x = -0.25, .z = 1.0}},
                     {.width = 12.5,
                      .floor = 2.25,
                      .depth = 1.75,
                      .reference_radius = 12500.0,
                      .band = 700.0}),
        Erode{.seed = 0x0f1e2d3c4b5a6978ULL,
              .amplitude = 35.5,
              .wavelength = 312.5,
              .octaves = 9,
              .gain = 0.45,
              .full_slope = 0.35,
              .foot_height = -12.25,
              .peak_height = 980.0,
              .reference_radius = 12500.0,
              .ramp = {{.height = 0.0, .scale = 0.1}, {.height = 600.0, .scale = 1.0}}},
    };
}

ws::ErrorCode code_of(std::uint16_t kind, const std::vector<std::byte>& payload) {
    const auto result = decode(kind, payload);
    REQUIRE_FALSE(result);
    return result.error().code;
}

} // namespace

TEST_CASE("operations survive encoding bit for bit", "[model][codec]") {
    for (const Operation& op : samples()) {
        const EncodedOperation e = unwrap(encode(op));
        CHECK(unwrap(decode(static_cast<std::uint16_t>(e.kind), e.payload)) == op);
    }
}

TEST_CASE("each operation type has its own kind", "[model][codec]") {
    const std::vector<Operation> ops = samples();
    CHECK(unwrap(encode(ops[0])).kind == OperationKind::Boolean);
    CHECK(unwrap(encode(ops[3])).kind == OperationKind::Displace);
    CHECK(unwrap(encode(ops[5])).kind == OperationKind::Paint);
    CHECK(unwrap(encode(ops[6])).kind == OperationKind::Uplift);
    CHECK(unwrap(encode(ops[7])).kind == OperationKind::SurfacePaint);
    CHECK(unwrap(encode(ops[9])).kind == OperationKind::SurfacePaint);
    CHECK(unwrap(encode(ops[10])).kind == OperationKind::Valley);
    CHECK(unwrap(encode(ops[11])).kind == OperationKind::Hollow);
    CHECK(unwrap(encode(ops[12])).kind == OperationKind::Erode);
}

TEST_CASE("the payload layout is fixed", "[model][codec]") {
    const Operation op = Paint{.shape = Sphere{.centre = {.x = 1.0}, .radius = 2.0}, .material = 3};
    const auto payload = unwrap(encode(op)).payload;
    REQUIRE(payload.size() == 1 + 2 + 1 + (4 * 8));
    CHECK(payload[0] == std::byte{operation_format_version});
    CHECK(payload[1] == std::byte{3});
    CHECK(payload[2] == std::byte{0});
    CHECK(payload[3] == std::byte{0});
    // centre.x = 1.0 is 0x3ff0000000000000, little-endian.
    CHECK(payload[11] == std::byte{0x3f});
    CHECK(payload[10] == std::byte{0xf0});
}

TEST_CASE("invalid operations are not encoded", "[model][codec]") {
    const Operation op = ShapeOp{.shape = Sphere{.centre = {}, .radius = -1.0}};
    CHECK(encode(op).error().code == ws::ErrorCode::InvalidArgument);
}

TEST_CASE("operation decoding classifies what it refuses", "[model][codec]") {
    const auto shape = unwrap(encode(samples()[1]));
    const auto kind = static_cast<std::uint16_t>(shape.kind);

    SECTION("empty") {
        CHECK(code_of(kind, {}) == ws::ErrorCode::Parse);
    }
    SECTION("unknown kind") {
        CHECK(code_of(99, shape.payload) == ws::ErrorCode::Unsupported);
    }
    SECTION("newer version") {
        auto payload = shape.payload;
        payload[0] = std::byte{operation_format_version + 1};
        CHECK(code_of(kind, payload) == ws::ErrorCode::Unsupported);
    }
    SECTION("cut short") {
        for (std::size_t n = 1; n < shape.payload.size(); ++n) {
            const std::vector<std::byte> cut(
                shape.payload.begin(), shape.payload.begin() + static_cast<std::ptrdiff_t>(n));
            REQUIRE(code_of(kind, cut) == ws::ErrorCode::Parse);
        }
    }
    SECTION("trailing bytes") {
        auto payload = shape.payload;
        payload.push_back(std::byte{0});
        CHECK(code_of(kind, payload) == ws::ErrorCode::Corrupt);
    }
    SECTION("unknown shape") {
        auto payload = shape.payload;
        payload[12] = std::byte{9};
        CHECK(code_of(kind, payload) == ws::ErrorCode::Corrupt);
    }
    SECTION("values no valid operation has") {
        auto payload = shape.payload;
        payload[1] = std::byte{7};
        CHECK(code_of(kind, payload) == ws::ErrorCode::Corrupt);
        const auto nan_radius = std::bit_cast<double>(0x7ff8000000000000ULL);
        auto bits = std::bit_cast<std::uint64_t>(nan_radius);
        auto broken = shape.payload;
        for (std::size_t i = 0; i < 8; ++i) {
            broken[broken.size() - 8 + i] = static_cast<std::byte>((bits >> (8U * i)) & 0xFFU);
        }
        CHECK(code_of(kind, broken) == ws::ErrorCode::Corrupt);
    }
}

TEST_CASE("displacement decoding refuses ramps it cannot hold", "[model][codec]") {
    const Displace d = std::get<Displace>(samples()[3]);
    const auto kind = static_cast<std::uint16_t>(OperationKind::Displace);
    const auto encoded = unwrap(encode(d)).payload;
    // The stop count follows the fixed fields; each stop is two doubles, then the warp.
    constexpr std::size_t warp_bytes = 8 + 8 + 8 + 1;
    const std::size_t count_at = encoded.size() - warp_bytes - (d.ramp.size() * 16) - 1;
    REQUIRE(encoded[count_at] == std::byte{2});

    SECTION("more stops than any ramp holds") {
        auto payload = encoded;
        payload[count_at] = std::byte{max_ramp_stops + 1};
        CHECK(code_of(kind, payload) == ws::ErrorCode::Corrupt);
    }
    SECTION("stops out of order") {
        auto payload = encoded;
        const auto first = payload.begin() + static_cast<std::ptrdiff_t>(count_at + 1);
        std::swap_ranges(first, first + 16, first + 16);
        CHECK(code_of(kind, payload) == ws::ErrorCode::Corrupt);
    }
    SECTION("cut short inside the ramp") {
        const std::vector<std::byte> cut(
            encoded.begin(), encoded.end() - static_cast<std::ptrdiff_t>(warp_bytes + 8));
        CHECK(code_of(kind, cut) == ws::ErrorCode::Parse);
    }
}

TEST_CASE("erosion decoding refuses what no erosion holds", "[model][codec]") {
    const auto kind = static_cast<std::uint16_t>(OperationKind::Erode);
    const auto encoded = unwrap(encode(samples()[12])).payload;
    // Version, octaves, seed, then amplitude, wavelength, gain and full slope before the heights.
    constexpr std::size_t valley_at = 1 + 1 + 8 + (4 * 8);
    SECTION("valleys above peaks") {
        auto payload = encoded;
        const auto valley = payload.begin() + static_cast<std::ptrdiff_t>(valley_at);
        std::swap_ranges(valley, valley + 8, valley + 8);
        CHECK(code_of(kind, payload) == ws::ErrorCode::Corrupt);
    }
    SECTION("more ramp stops than any ramp holds") {
        auto payload = encoded;
        payload[encoded.size() - (std::size_t{2} * 16) - 1] = std::byte{max_ramp_stops + 1};
        CHECK(code_of(kind, payload) == ws::ErrorCode::Corrupt);
    }
    SECTION("cut short") {
        const std::vector<std::byte> cut(encoded.begin(), encoded.end() - 1);
        CHECK(code_of(kind, cut) == ws::ErrorCode::Parse);
    }
}

TEST_CASE("a surface paint's loop is optional, an uplift's is not", "[model][codec]") {
    const auto whole = unwrap(encode(samples()[8]));
    CHECK(std::get<SurfacePaint>(
              unwrap(decode(static_cast<std::uint16_t>(whole.kind), whole.payload)))
              .loop == nullptr);
    // An uplift whose vertex count is zero.
    auto uplift = unwrap(encode(samples()[6])).payload;
    constexpr std::size_t count_at = 1 + (3 * 8);
    uplift.resize(count_at + 4);
    for (std::size_t i = 0; i < 4; ++i) {
        uplift[count_at + i] = std::byte{0};
    }
    CHECK(code_of(static_cast<std::uint16_t>(OperationKind::Uplift), uplift) ==
          ws::ErrorCode::Corrupt);
}

TEST_CASE("uplift decoding refuses loops it cannot hold", "[model][codec]") {
    const auto uplift = unwrap(encode(samples()[6]));
    const auto kind = static_cast<std::uint16_t>(uplift.kind);
    // version, three doubles, then the vertex count.
    constexpr std::size_t count_at = 1 + (3 * 8);

    auto huge = uplift.payload;
    huge[count_at + 3] = std::byte{0x40};
    CHECK(code_of(kind, huge) == ws::ErrorCode::Parse);

    auto two = uplift.payload;
    two[count_at] = std::byte{2};
    two.resize(count_at + 4 + (std::size_t{2} * 32));
    CHECK(code_of(kind, two) == ws::ErrorCode::Corrupt);

    auto stretched = uplift.payload;
    // The first vertex's x, doubled, is no longer a unit vector.
    stretched[count_at + 4 + 7] = std::byte{0x40};
    CHECK(code_of(kind, stretched) == ws::ErrorCode::Corrupt);
}

TEST_CASE("valley decoding refuses courses it cannot hold", "[model][codec]") {
    const auto valley = unwrap(encode(samples()[10]));
    const auto kind = static_cast<std::uint16_t>(valley.kind);
    // version, two doubles, then the vertex count, then seven doubles per vertex.
    constexpr std::size_t count_at = 1 + (std::size_t{2} * 8);
    constexpr std::size_t vertex_bytes = std::size_t{7} * 8;

    auto huge = valley.payload;
    huge[count_at + 3] = std::byte{0x40};
    CHECK(code_of(kind, huge) == ws::ErrorCode::Parse);

    auto one = valley.payload;
    one[count_at] = std::byte{1};
    one.resize(count_at + 4 + vertex_bytes);
    CHECK(code_of(kind, one) == ws::ErrorCode::Corrupt);

    auto stretched = valley.payload;
    // The first vertex's x, doubled, is no longer a unit vector.
    stretched[count_at + 4 + 7] = std::byte{0x40};
    CHECK(code_of(kind, stretched) == ws::ErrorCode::Corrupt);

    auto flooded = valley.payload;
    // The first bed's sign bit: a negative radius.
    flooded[count_at + 4 + (std::size_t{4} * 8) + 7] ^= std::byte{0x80};
    CHECK(code_of(kind, flooded) == ws::ErrorCode::Corrupt);
}

TEST_CASE("hollow decoding refuses courses it cannot hold", "[model][codec]") {
    const auto hollow = unwrap(encode(samples()[11]));
    const auto kind = static_cast<std::uint16_t>(hollow.kind);
    // version, two doubles, then the vertex count, then six doubles per vertex.
    constexpr std::size_t count_at = 1 + (std::size_t{2} * 8);
    constexpr std::size_t vertex_bytes = std::size_t{6} * 8;

    auto huge = hollow.payload;
    huge[count_at + 3] = std::byte{0x40};
    CHECK(code_of(kind, huge) == ws::ErrorCode::Parse);

    auto one = hollow.payload;
    one[count_at] = std::byte{1};
    one.resize(count_at + 4 + vertex_bytes);
    CHECK(code_of(kind, one) == ws::ErrorCode::Corrupt);

    auto raised = hollow.payload;
    // The first depth's sign bit: a hollow that raises the ground.
    raised[count_at + 4 + (std::size_t{4} * 8) + 7] ^= std::byte{0x80};
    CHECK(code_of(kind, raised) == ws::ErrorCode::Corrupt);
}

TEST_CASE("version 2 to 4 operations still decode", "[model][codec]") {
    // The same layouts but for displacements, which before version 5 had no warp after the ramp,
    // uplifts, which before version 4 had none after the loop, and surface paints, which before
    // version 3 had no course after the loop.
    constexpr std::size_t warp_bytes = 8 + 8 + 8 + 1;
    for (const std::uint8_t version : {std::uint8_t{2}, std::uint8_t{3}, std::uint8_t{4}}) {
        for (Operation op : samples()) {
            if (const auto* paint = std::get_if<SurfacePaint>(&op);
                version == 2 && paint != nullptr && paint->course != nullptr) {
                continue;
            }
            EncodedOperation e = unwrap(encode(op));
            e.payload[0] = std::byte{version};
            if (e.kind == OperationKind::SurfacePaint && version == 2) {
                e.payload.resize(e.payload.size() - 4);
            }
            if (auto* uplift = std::get_if<Uplift>(&op); uplift != nullptr && version < 4) {
                e.payload.resize(e.payload.size() - warp_bytes);
                uplift->warp = {};
            }
            if (auto* displace = std::get_if<Displace>(&op)) {
                e.payload.resize(e.payload.size() - warp_bytes);
                displace->warp = {};
            }
            CHECK(unwrap(decode(static_cast<std::uint16_t>(e.kind), e.payload)) == op);
        }
    }
}
