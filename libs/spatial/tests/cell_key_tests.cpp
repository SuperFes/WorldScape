#include <ws/spatial/cell_key.hpp>

#include <ws/spatial/morton.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstdint>
#include <random>
#include <unordered_set>
#include <vector>

using namespace ws::spatial;
using ws::U128;
using ws::testing::unwrap;

namespace {

// Bit-by-bit reference for the magic-number interleave.
U128 naive_encode(MortonAxes a) {
    U128 out{};
    for (unsigned i = 0; i < morton_axis_bits; ++i) {
        const auto bit = [&](std::uint64_t v) { return U128::from((v >> i) & 1U); };
        out =
            out | (bit(a.x) << (3 * i)) | (bit(a.y) << ((3 * i) + 1)) | (bit(a.z) << ((3 * i) + 2));
    }
    return out;
}

CellKey key(std::uint8_t depth, std::uint64_t x, std::uint64_t y, std::uint64_t z) {
    return unwrap(CellKey::from_coord(CellCoord{.depth = depth, .x = x, .y = y, .z = z}));
}

CellCoord random_coord(std::mt19937_64& rng, std::uint8_t depth) {
    const std::uint64_t mask = (std::uint64_t{1} << depth) - 1;
    return CellCoord{.depth = depth, .x = rng() & mask, .y = rng() & mask, .z = rng() & mask};
}

} // namespace

TEST_CASE("morton encoding matches a bit-by-bit interleave", "[spatial][morton]") {
    std::mt19937_64 rng{42U};
    constexpr std::uint64_t mask42 = (std::uint64_t{1} << 42U) - 1;
    for (int i = 0; i < 20'000; ++i) {
        const MortonAxes a{.x = rng() & mask42, .y = rng() & mask42, .z = rng() & mask42};
        const U128 code = morton_encode(a);
        REQUIRE(code == naive_encode(a));
        REQUIRE(code.bit_width() <= 126);
        REQUIRE(morton_decode(code) == a);
    }
    STATIC_CHECK(morton_encode(MortonAxes{.x = 1, .y = 0, .z = 0}) == U128::from(1));
    STATIC_CHECK(morton_encode(MortonAxes{.x = 0, .y = 1, .z = 0}) == U128::from(2));
    STATIC_CHECK(morton_encode(MortonAxes{.x = 0, .y = 0, .z = 1}) == U128::from(4));
    STATIC_CHECK(morton_encode(MortonAxes{.x = 1U << 21U, .y = 0, .z = 0}) == U128::bit(63));
}

TEST_CASE("cell keys round-trip through coordinates and bits", "[spatial][cell_key]") {
    std::mt19937_64 rng{7U};
    for (std::uint8_t depth = 0; depth <= max_depth; ++depth) {
        for (int i = 0; i < 200; ++i) {
            const CellCoord c = random_coord(rng, depth);
            const CellKey k = unwrap(CellKey::from_coord(c));
            REQUIRE(k.depth() == depth);
            REQUIRE(k.coord() == c);
            REQUIRE(CellKey::from_bits(k.bits()) == k);
        }
    }
}

TEST_CASE("the root is depth zero and the default key", "[spatial][cell_key]") {
    STATIC_CHECK(CellKey{} == CellKey::root());
    STATIC_CHECK(CellKey::root().depth() == 0);
    STATIC_CHECK(CellKey::root().is_root());
    STATIC_CHECK_FALSE(CellKey::root().parent());
    CHECK(CellKey::root().coord() == CellCoord{});
    CHECK(CellKey::root().to_string() == "d0(0,0,0)");
}

TEST_CASE("invalid coordinates and bits are refused", "[spatial][cell_key]") {
    CHECK_FALSE(CellKey::from_coord(CellCoord{.depth = 43}));
    CHECK_FALSE(CellKey::from_coord(CellCoord{.depth = 0, .x = 1}));
    CHECK_FALSE(CellKey::from_coord(CellCoord{.depth = 3, .x = 0, .y = 8, .z = 0}));
    CHECK(CellKey::from_coord(CellCoord{.depth = 3, .x = 7, .y = 7, .z = 7}));

    CHECK_FALSE(CellKey::from_bits(U128{}));
    CHECK_FALSE(CellKey::from_bits(U128::from(2)));    // sentinel at bit 1
    CHECK_FALSE(CellKey::from_bits(U128::from(0x1F))); // sentinel at bit 4
    CHECK_FALSE(CellKey::from_bits(U128::bit(127)));   // depth would be 42 1/3
    CHECK(CellKey::from_bits(U128::bit(126)));
    CHECK(CellKey::from_bits(~U128{} >> 1U));
}

TEST_CASE("parent, child and octant are consistent", "[spatial][cell_key]") {
    const CellKey k = key(5, 10, 21, 3);
    CHECK(k.to_string() == "d5(10,21,3)");
    CHECK(k.octant() == octant_of(false, true, true));
    CHECK(k.parent() == key(4, 5, 10, 1));

    for (std::uint8_t o = 0; o < 8; ++o) {
        const CellKey c = unwrap(k.child(o));
        CHECK(c.octant() == o);
        CHECK(c.parent() == k);
        CHECK(c.coord() == CellCoord{.depth = 6,
                                     .x = 20U + (o & 1U),
                                     .y = 42U + ((o >> 1U) & 1U),
                                     .z = 6U + ((o >> 2U) & 1U)});
    }
    const CellKey deepest = key(max_depth, 1, 2, 3);
    CHECK_FALSE(deepest.child(0));
}

TEST_CASE("ancestry and containment", "[spatial][cell_key]") {
    const CellKey k = key(20, 123456, 654321, 99999);
    CHECK(k.ancestor(20) == k);
    CHECK(k.ancestor(0) == CellKey::root());
    CHECK(k.ancestor(17) == key(17, 123456 >> 3U, 654321 >> 3U, 99999 >> 3U));
    CHECK_FALSE(k.ancestor(21));

    CHECK(CellKey::root().contains(k));
    CHECK(k.contains(k));
    CHECK(unwrap(k.ancestor(10)).contains(k));
    CHECK_FALSE(k.contains(unwrap(k.ancestor(10))));
    CHECK_FALSE(key(20, 123457, 654321, 99999).contains(k));
}

TEST_CASE("same-depth key order is Morton order", "[spatial][cell_key]") {
    std::mt19937_64 rng{99U};
    for (int i = 0; i < 5'000; ++i) {
        const auto depth = static_cast<std::uint8_t>(1 + (rng() % max_depth));
        const CellCoord a = random_coord(rng, depth);
        const CellCoord b = random_coord(rng, depth);
        const U128 ma = naive_encode(MortonAxes{.x = a.x, .y = a.y, .z = a.z});
        const U128 mb = naive_encode(MortonAxes{.x = b.x, .y = b.y, .z = b.z});
        REQUIRE((unwrap(CellKey::from_coord(a)) < unwrap(CellKey::from_coord(b))) == (ma < mb));
    }
    CHECK(CellKey::root() < key(1, 0, 0, 0));
    CHECK(key(1, 1, 1, 1) < key(2, 0, 0, 0));
}

TEST_CASE("descendants of a cell form one contiguous key range", "[spatial][cell_key]") {
    const CellKey k = key(3, 5, 2, 6);
    const KeyRange range = unwrap(k.descendants(5));

    // Every depth-5 cell is inside the range exactly when k contains it.
    std::size_t inside = 0;
    for (std::uint64_t x = 0; x < 32; ++x) {
        for (std::uint64_t y = 0; y < 32; ++y) {
            for (std::uint64_t z = 0; z < 32; ++z) {
                const CellKey c = key(5, x, y, z);
                REQUIRE(range.contains(c) == k.contains(c));
                inside += range.contains(c) ? 1U : 0U;
            }
        }
    }
    CHECK(inside == 64);

    CHECK(unwrap(k.descendants(3)).first == k.bits());
    CHECK(unwrap(k.descendants(3)).last == k.bits());
    CHECK_FALSE(k.descendants(2));
    CHECK_FALSE(k.descendants(max_depth + 1));
    const KeyRange deepest = unwrap(CellKey::root().descendants(max_depth));
    CHECK(deepest.first == U128::bit(126));
    CHECK(deepest.last == ~U128{} >> 1U);
}

TEST_CASE("cell keys hash without trivial collisions", "[spatial][cell_key]") {
    std::unordered_set<std::size_t> hashes;
    std::vector<CellKey> keys;
    for (std::uint64_t x = 0; x < 16; ++x) {
        for (std::uint64_t y = 0; y < 16; ++y) {
            for (std::uint64_t z = 0; z < 16; ++z) {
                keys.push_back(key(4, x, y, z));
                keys.push_back(key(30, x, y, z));
            }
        }
    }
    for (const CellKey& k : keys) {
        hashes.insert(std::hash<CellKey>{}(k));
    }
    CHECK(hashes.size() == keys.size());
    CHECK(std::ranges::is_sorted(std::vector{key(2, 0, 0, 0), key(2, 1, 0, 0), key(2, 0, 1, 0)}));
}
