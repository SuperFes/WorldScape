#include <ws/surface/patch_codec.hpp>

#include <ws/mesh/solid.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <vector>

using namespace ws::surface;
using ws::testing::unwrap;

namespace {

Patch sample() {
    // A sphere far from the origin, so positions use every bit of their doubles.
    return Patch{.ground = unwrap(ws::mesh::Solid::sphere(
                                      {.x = 6371000.125, .y = -1234.5678, .z = 0.1}, 3.3, 24, 7))
                               .mesh(),
                 .solid_corners = 0x35};
}

} // namespace

TEST_CASE("a patch comes back to the bit", "[surface][codec]") {
    auto compressor = unwrap(ws::zstd::Compressor::create());
    auto decompressor = unwrap(ws::zstd::Decompressor::create());
    const Patch p = sample();
    const auto bytes = unwrap(encode_patch(p, compressor));
    CHECK(unwrap(decode_patch(bytes, decompressor)) == p);
    // Empty patches too, wholly solid or not.
    for (const ws::mesh::CornerMask corners :
         {ws::mesh::CornerMask{0x00}, ws::mesh::CornerMask{0xFF}}) {
        const Patch none{.ground = {}, .solid_corners = corners};
        CHECK(unwrap(decode_patch(unwrap(encode_patch(none, compressor)), decompressor)) == none);
    }
}

TEST_CASE("damaged patches are refused", "[surface][codec]") {
    auto compressor = unwrap(ws::zstd::Compressor::create());
    auto decompressor = unwrap(ws::zstd::Decompressor::create());
    const auto bytes = unwrap(encode_patch(sample(), compressor));
    // Cut short anywhere.
    for (std::size_t n = 0; n < bytes.size(); n += 7) {
        CHECK_FALSE(decode_patch(std::span{bytes}.first(n), decompressor));
    }
    // Any byte flipped: the header's fields or the frame's checksum catch it.
    for (std::size_t k = 0; k < bytes.size(); ++k) {
        auto damaged = bytes;
        damaged[k] ^= std::byte{0x5A};
        CHECK_FALSE(decode_patch(damaged, decompressor));
    }
}

TEST_CASE("meshes that are not valid are refused when read", "[surface][codec]") {
    auto compressor = unwrap(ws::zstd::Compressor::create());
    auto decompressor = unwrap(ws::zstd::Decompressor::create());
    Patch p = sample();
    p.ground.triangles.front().corners[1] = static_cast<std::uint32_t>(p.ground.positions.size());
    CHECK_FALSE(decode_patch(unwrap(encode_patch(p, compressor)), decompressor));
}
