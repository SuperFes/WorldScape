#include <ws/dmath/hash.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <bit>
#include <cstdint>

namespace dm = ws::dmath;

TEST_CASE("mix64 is SplitMix64's finalizer", "[dmath][hash]") {
    // SplitMix64 seeded with 0 first outputs mix64(golden gamma).
    STATIC_CHECK(dm::mix64(0x9e3779b97f4a7c15ULL) == 0xe220a8397b1dcdafULL);
    STATIC_CHECK(dm::mix64(0) == 0);
}

TEST_CASE("hash depends on seed, values and their order", "[dmath][hash]") {
    STATIC_CHECK(dm::hash(1, 2, 3) != dm::hash(1, 3, 2));
    STATIC_CHECK(dm::hash(1, 2, 3) != dm::hash(2, 2, 3));
    STATIC_CHECK(dm::hash(1, 2) != dm::hash(1, 2, 0));
    STATIC_CHECK(dm::hash(1, -1) == dm::hash(1, UINT64_MAX));
    STATIC_CHECK(dm::derive(7, "plates") != dm::derive(7, "climate"));
    STATIC_CHECK(dm::derive(7, "plates") != dm::derive(8, "plates"));
}

// Generated worlds depend on these exact bits.
TEST_CASE("hash values are pinned", "[dmath][hash][determinism]") {
    STATIC_CHECK(dm::hash(42, 1, -2, 3) == 0xb2f601ab0e2d4c4fULL);
    STATIC_CHECK(dm::derive(42, "terrain") == 0xb0ce33a04eab6b3aULL);
}

TEST_CASE("unit doubles cover [0, 1) exactly", "[dmath][hash]") {
    STATIC_CHECK(dm::unit_double(0) == 0.0);
    STATIC_CHECK(dm::unit_double(UINT64_MAX) == 1.0 - 0x1p-53);
    STATIC_CHECK(dm::unit_double(1ULL << 63U) == 0.5);
    STATIC_CHECK(dm::signed_unit_double(0) == -1.0);
    STATIC_CHECK(dm::signed_unit_double(1ULL << 63U) == 0.0);
}

TEST_CASE("lattice hashes have balanced bits and full avalanche", "[dmath][hash]") {
    std::array<int, 64> ones{};
    long long flipped = 0;
    int samples = 0;
    for (std::int64_t x = -20; x < 20; ++x) {
        for (std::int64_t y = -20; y < 20; ++y) {
            for (std::int64_t z = -20; z < 20; ++z) {
                const std::uint64_t h = dm::hash(99, x, y, z);
                for (std::size_t bit = 0; bit < 64; ++bit) {
                    ones.at(bit) += static_cast<int>((h >> bit) & 1U);
                }
                flipped += std::popcount(h ^ dm::hash(99, x ^ 1, y, z));
                ++samples;
            }
        }
    }
    for (const int count : ones) {
        CHECK(count > samples * 48 / 100);
        CHECK(count < samples * 52 / 100);
    }
    const double mean_flipped = static_cast<double>(flipped) / samples;
    CHECK(mean_flipped > 31.5);
    CHECK(mean_flipped < 32.5);
}
