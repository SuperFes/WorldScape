#include <ws/core/u128.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <random>

using ws::U128;

namespace {

#if defined(__SIZEOF_INT128__)
// The compiler's own 128-bit type is the reference; __extension__ keeps -Wpedantic quiet.
__extension__ using Ref = unsigned __int128;

Ref to_ref(U128 v) {
    return (static_cast<Ref>(v.hi) << 64U) | v.lo;
}
U128 from_ref(Ref v) {
    return U128{.hi = static_cast<std::uint64_t>(v >> 64U), .lo = static_cast<std::uint64_t>(v)};
}
#endif

} // namespace

TEST_CASE("U128 basics", "[core][u128]") {
    STATIC_CHECK(U128::from(5).lo == 5);
    STATIC_CHECK(U128::bit(64) == U128{.hi = 1, .lo = 0});
    STATIC_CHECK(U128::bit(128).is_zero());
    STATIC_CHECK(U128::low_mask(0).is_zero());
    STATIC_CHECK(U128::low_mask(70) == U128{.hi = 0x3F, .lo = ~std::uint64_t{0}});
    STATIC_CHECK(U128::low_mask(128) == ~U128{});
    STATIC_CHECK(U128{}.bit_width() == 0);
    STATIC_CHECK(U128::bit(127).bit_width() == 128);
    STATIC_CHECK(U128::bit(0).bit_width() == 1);
    STATIC_CHECK(U128::bit(100).test(100));
    STATIC_CHECK_FALSE(U128::bit(100).test(99));
    STATIC_CHECK(U128{.hi = 1, .lo = 0} > U128{.hi = 0, .lo = ~std::uint64_t{0}});
}

TEST_CASE("U128 shifts saturate to zero past the width", "[core][u128]") {
    constexpr U128 all = ~U128{};
    CHECK((all << 128).is_zero());
    CHECK((all >> 128).is_zero());
    CHECK((all << 1000).is_zero());
    CHECK((all << 0) == all);
    CHECK((all >> 0) == all);
    CHECK((all >> 127) == U128::from(1));
    CHECK((U128::from(1) << 127) == U128{.hi = std::uint64_t{1} << 63U, .lo = 0});
}

#if defined(__SIZEOF_INT128__)
TEST_CASE("U128 matches the compiler's 128-bit integer", "[core][u128]") {
    std::mt19937_64 rng{0x5eedU};
    for (int i = 0; i < 20'000; ++i) {
        const U128 a{.hi = rng(), .lo = rng()};
        const U128 b{.hi = rng(), .lo = rng()};
        const auto shift = static_cast<unsigned>(rng() % 128U);
        const std::uint64_t small = rng();

        REQUIRE(from_ref(to_ref(a) | to_ref(b)) == (a | b));
        REQUIRE(from_ref(to_ref(a) & to_ref(b)) == (a & b));
        REQUIRE(from_ref(to_ref(a) ^ to_ref(b)) == (a ^ b));
        REQUIRE(from_ref(~to_ref(a)) == ~a);
        REQUIRE(from_ref(to_ref(a) << shift) == (a << shift));
        REQUIRE(from_ref(to_ref(a) >> shift) == (a >> shift));
        REQUIRE(from_ref(to_ref(a) - small) == (a - small));
        REQUIRE((to_ref(a) < to_ref(b)) == (a < b));
        REQUIRE((to_ref(a) == to_ref(b)) == (a == b));
    }
}
#endif
