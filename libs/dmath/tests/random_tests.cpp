#include <ws/dmath/random.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <limits>

namespace dm = ws::dmath;

TEST_CASE("the same seed gives the same sequence", "[dmath][random]") {
    dm::Rng a(123);
    dm::Rng b(123);
    dm::Rng c(124);
    int differs = 0;
    for (int i = 0; i < 1000; ++i) {
        const std::uint64_t va = a.next();
        CHECK(va == b.next());
        differs += va != c.next() ? 1 : 0;
    }
    CHECK(differs == 1000);
}

// Generated worlds depend on these exact bits.
TEST_CASE("sequences are pinned", "[dmath][random][determinism]") {
    // xoshiro256** reference outputs for a SplitMix64(0)-seeded state.
    dm::Rng rng(0);
    CHECK(rng.next() == 0x99ec5f36cb75f2b4ULL);
    CHECK(rng.next() == 0xbf6e1f784956452aULL);
    dm::Rng normals(5);
    CHECK(normals.normal() == -0x1.526c3327a1fd9p-1);
}

TEST_CASE("uniform values stay in range with the right mean", "[dmath][random]") {
    dm::Rng rng(1);
    double sum = 0.0;
    constexpr int n = 100'000;
    for (int i = 0; i < n; ++i) {
        const double u = rng.uniform();
        REQUIRE(u >= 0.0);
        REQUIRE(u < 1.0);
        sum += u;
        const double v = rng.uniform(-3.0, 5.0);
        REQUIRE(v >= -3.0);
        REQUIRE(v < 5.0);
    }
    CHECK(sum / n > 0.495);
    CHECK(sum / n < 0.505);
}

TEST_CASE("below and between are unbiased and inclusive", "[dmath][random]") {
    dm::Rng rng(2);
    std::array<int, 7> counts{};
    constexpr int n = 70'000;
    for (int i = 0; i < n; ++i) {
        counts.at(rng.below(7)) += 1;
    }
    for (const int count : counts) {
        CHECK(count > 9'500);
        CHECK(count < 10'500);
    }
    bool saw_lo = false;
    bool saw_hi = false;
    for (int i = 0; i < 10'000; ++i) {
        const std::int64_t v = rng.between(-3, 3);
        REQUIRE(v >= -3);
        REQUIRE(v <= 3);
        saw_lo = saw_lo || v == -3;
        saw_hi = saw_hi || v == 3;
    }
    CHECK(saw_lo);
    CHECK(saw_hi);
    constexpr auto lo = std::numeric_limits<std::int64_t>::min();
    constexpr auto hi = std::numeric_limits<std::int64_t>::max();
    (void)rng.between(lo, hi);
    CHECK(rng.between(5, 5) == 5);
    CHECK(rng.below(1) == 0);
}

TEST_CASE("normal values have mean 0 and deviation 1", "[dmath][random]") {
    dm::Rng rng(3);
    double sum = 0.0;
    double squares = 0.0;
    constexpr int n = 100'000;
    for (int i = 0; i < n; ++i) {
        const double v = rng.normal();
        sum += v;
        squares += v * v;
    }
    const double mean = sum / n;
    CHECK(mean > -0.01);
    CHECK(mean < 0.01);
    const double variance = (squares / n) - (mean * mean);
    CHECK(variance > 0.98);
    CHECK(variance < 1.02);
}
