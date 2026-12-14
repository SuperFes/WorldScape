#include <ws/spatial/units.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <limits>

using namespace ws::spatial;
using ws::testing::unwrap;

namespace {
constexpr std::int64_t i64_max = std::numeric_limits<std::int64_t>::max();
constexpr std::int64_t i64_min = std::numeric_limits<std::int64_t>::min();
} // namespace

TEST_CASE("metres convert to fixed-point units", "[spatial][units]") {
    CHECK(metres_to_units(1.0) == units_per_metre);
    CHECK(metres_to_units(0.25) == units_per_metre / 4);
    CHECK(metres_to_units(-12'500.0) == -12'500 * units_per_metre);
    // 2^-17 m is half a unit: ties round away from zero.
    CHECK(metres_to_units(0x1p-17) == 1);
    CHECK(metres_to_units(-0x1p-17) == -1);
    CHECK(metres_to_units(0x1p-18) == 0);
}

TEST_CASE("metres outside the representable range are refused", "[spatial][units]") {
    CHECK_FALSE(metres_to_units(std::numeric_limits<double>::quiet_NaN()));
    CHECK_FALSE(metres_to_units(std::numeric_limits<double>::infinity()));
    CHECK_FALSE(metres_to_units(-std::numeric_limits<double>::infinity()));
    CHECK_FALSE(metres_to_units(0x1p47));
    CHECK(metres_to_units(-0x1p47) == i64_min);
    CHECK_FALSE(metres_to_units(-0x1p48));
    CHECK_FALSE(offset_from_metres(Vec3d{.x = 0.0, .y = 1e30, .z = 0.0}));
}

TEST_CASE("units convert back to metres exactly", "[spatial][units]") {
    CHECK(units_to_metres(units_per_metre * 3) == 3.0);
    CHECK(units_to_metres(1) == 0x1p-16);
    const WorldPos p = unwrap(position_from_metres(Vec3d{.x = 1.5, .y = -2.25, .z = 6371000.0}));
    CHECK(to_metres(p - WorldPos{}) == Vec3d{.x = 1.5, .y = -2.25, .z = 6371000.0});
}

TEST_CASE("position arithmetic is checked", "[spatial][units]") {
    const WorldPos a{.x = 10, .y = 20, .z = 30};
    const WorldOffset d{.x = -5, .y = 5, .z = 0};
    CHECK(a + d == WorldPos{.x = 5, .y = 25, .z = 30});
    CHECK((a + d) - a == d);
    CHECK(d + d == WorldOffset{.x = -10, .y = 10, .z = 0});

    CHECK_FALSE(try_translate(WorldPos{.x = i64_max, .y = 0, .z = 0}, WorldOffset{.x = 1}));
    CHECK_FALSE(try_difference(WorldPos{.x = i64_min}, WorldPos{.x = 1}));
    CHECK_FALSE(try_add(WorldOffset{.z = i64_max}, WorldOffset{.z = 1}));
}

TEST_CASE("relative positions are small, precise floats", "[spatial][units]") {
    // Far from the origin absolute doubles lose precision; the difference must not.
    const WorldPos origin{.x = i64_max - 10, .y = 0, .z = 0};
    const WorldPos p{.x = i64_max, .y = 1, .z = -1};
    CHECK(unwrap(relative_metres(p, origin)) ==
          Vec3d{.x = 10.0 / 65536.0, .y = 1.0 / 65536.0, .z = -1.0 / 65536.0});
    CHECK_FALSE(relative_metres(WorldPos{.x = i64_max}, WorldPos{.x = i64_min}));
}
