#include <ws/surface/lod_group.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstddef>
#include <vector>

using ws::surface::LodGroup;
using ws::testing::unwrap;

namespace {

ws::mesh::Cluster cluster(double lift) {
    ws::mesh::Cluster c;
    // Values that only survive if stored to the bit.
    c.mesh.positions = {{.x = 1000.0 / 3.0, .y = std::nextafter(2.0, 3.0), .z = lift},
                        {.x = 334.0, .y = 2.0, .z = lift + 0.1},
                        {.x = 333.5, .y = 3.0, .z = lift - 1e-12}};
    c.mesh.triangles = {{.corners = {0, 1, 2}, .material = 513}};
    c.error = 0.125;
    c.bounds = {.centre = {.x = 333.3, .y = 2.4, .z = lift}, .radius = 1.5};
    return c;
}

LodGroup group() {
    LodGroup g;
    g.level = 3;
    g.cell = {-12, 7, 900000000000};
    g.members = {{.level = 0, .place = {4, 5, 6}, .index = 2},
                 {.level = 2, .place = {-1, 0, 1}, .index = 0}};
    g.inputs = 0xDEADBEEF01234567ULL;
    g.simplified = true;
    g.made = {cluster(10.0), cluster(-4.0)};
    g.error = 0.125;
    g.bounds = g.made[0].bounds;
    for (auto& c : g.made) {
        c.bounds = g.bounds;
    }
    g.reach = {.min = {.x = -5, .y = -6, .z = -7}, .max = {.x = 8, .y = 9, .z = 10}};
    return g;
}

} // namespace

TEST_CASE("a level-of-detail group round-trips to the bit", "[surface][lod]") {
    auto compressor = unwrap(ws::zstd::Compressor::create());
    auto decompressor = unwrap(ws::zstd::Decompressor::create());
    const LodGroup original = group();
    const auto bytes = unwrap(ws::surface::encode_lod_group(original, compressor));
    CHECK(unwrap(ws::surface::decode_lod_group(bytes, decompressor)) == original);

    LodGroup passed = original;
    passed.simplified = false;
    passed.made.clear();
    const auto passed_bytes = unwrap(ws::surface::encode_lod_group(passed, compressor));
    CHECK(unwrap(ws::surface::decode_lod_group(passed_bytes, decompressor)) == passed);
}

TEST_CASE("a damaged level-of-detail group is refused", "[surface][lod]") {
    auto compressor = unwrap(ws::zstd::Compressor::create());
    auto decompressor = unwrap(ws::zstd::Decompressor::create());
    const auto bytes = unwrap(ws::surface::encode_lod_group(group(), compressor));
    for (const std::size_t cut :
         {std::size_t{0}, std::size_t{3}, bytes.size() / 2, bytes.size() - 1}) {
        const std::vector<std::byte> shorter(bytes.begin(),
                                             bytes.begin() + static_cast<std::ptrdiff_t>(cut));
        CHECK_FALSE(ws::surface::decode_lod_group(shorter, decompressor).has_value());
    }
    std::vector<std::byte> wrong = bytes;
    wrong.front() ^= std::byte{1};
    CHECK_FALSE(ws::surface::decode_lod_group(wrong, decompressor).has_value());
}

TEST_CASE("hash_clusters tells clusters apart", "[surface][lod]") {
    const std::vector<ws::mesh::Cluster> a{cluster(1.0)};
    std::vector<ws::mesh::Cluster> b = a;
    CHECK(ws::surface::hash_clusters(a) == ws::surface::hash_clusters(b));
    b[0].mesh.positions[1].z = std::nextafter(b[0].mesh.positions[1].z, 5.0);
    CHECK(ws::surface::hash_clusters(a) != ws::surface::hash_clusters(b));
    b = a;
    b[0].mesh.triangles[0].material = 1;
    CHECK(ws::surface::hash_clusters(a) != ws::surface::hash_clusters(b));
}
