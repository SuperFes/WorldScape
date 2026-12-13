#include <ws/core/checked.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <limits>

TEST_CASE("checked arithmetic detects overflow", "[core][checked]") {
    using I = std::int32_t;
    using U = std::uint32_t;
    constexpr I imax = std::numeric_limits<I>::max();
    constexpr I imin = std::numeric_limits<I>::min();
    constexpr U umax = std::numeric_limits<U>::max();

    CHECK(ws::checked_add(I{2}, I{3}) == 5);
    CHECK_FALSE(ws::checked_add(imax, I{1}));
    CHECK_FALSE(ws::checked_add(imin, I{-1}));
    CHECK_FALSE(ws::checked_add(umax, U{1}));

    CHECK(ws::checked_sub(I{2}, I{3}) == -1);
    CHECK_FALSE(ws::checked_sub(imin, I{1}));
    CHECK_FALSE(ws::checked_sub(U{0}, U{1}));

    CHECK(ws::checked_mul(I{-4}, I{5}) == -20);
    CHECK_FALSE(ws::checked_mul(imax, I{2}));
    CHECK_FALSE(ws::checked_mul(imin, I{-1}));
    CHECK_FALSE(ws::checked_mul(umax, U{2}));
}

TEST_CASE("checked_cast keeps values or refuses", "[core][checked]") {
    CHECK(ws::checked_cast<std::uint8_t>(255) == std::uint8_t{255});
    CHECK_FALSE(ws::checked_cast<std::uint8_t>(256));
    CHECK_FALSE(ws::checked_cast<std::uint32_t>(-1));
    CHECK(ws::checked_cast<std::int64_t>(std::uint32_t{4'000'000'000}) == 4'000'000'000);
}

TEST_CASE("checked arithmetic is usable at compile time", "[core][checked]") {
    STATIC_CHECK(ws::checked_add(1, 2) == 3);
    STATIC_CHECK_FALSE(ws::checked_add(std::numeric_limits<int>::max(), 1));
}
