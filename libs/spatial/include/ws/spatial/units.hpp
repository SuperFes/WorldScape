#pragma once

#include <ws/core/assert.hpp>
#include <ws/core/checked.hpp>

#include <cstdint>
#include <optional>

namespace ws::spatial {

// Authoritative positions are planet-independent 64-bit fixed point: 2^-16 m (~15 µm) per unit,
// giving +-2^47 m (~940 AU) of range. Integers keep every machine bit-identical; floating point
// appears only for values relative to a nearby origin (camera, chunk), where it is precise.
inline constexpr int fraction_bits = 16;
inline constexpr std::int64_t units_per_metre = std::int64_t{1} << fraction_bits;

// Displacement between two positions, in units.
struct WorldOffset {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    friend constexpr bool operator==(const WorldOffset&, const WorldOffset&) noexcept = default;
};

// Absolute position in the world frame, in units.
struct WorldPos {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    friend constexpr bool operator==(const WorldPos&, const WorldPos&) noexcept = default;
};

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    friend constexpr bool operator==(const Vec3d&, const Vec3d&) noexcept = default;
};

// Checked forms for values that come from outside (config, files, network): nullopt on overflow.
[[nodiscard]] constexpr std::optional<WorldPos> try_translate(WorldPos p, WorldOffset d) noexcept {
    const auto x = ws::checked_add(p.x, d.x);
    const auto y = ws::checked_add(p.y, d.y);
    const auto z = ws::checked_add(p.z, d.z);
    if (!x || !y || !z) {
        return std::nullopt;
    }
    return WorldPos{.x = *x, .y = *y, .z = *z};
}

// to - from.
[[nodiscard]] constexpr std::optional<WorldOffset> try_difference(WorldPos to,
                                                                  WorldPos from) noexcept {
    const auto x = ws::checked_sub(to.x, from.x);
    const auto y = ws::checked_sub(to.y, from.y);
    const auto z = ws::checked_sub(to.z, from.z);
    if (!x || !y || !z) {
        return std::nullopt;
    }
    return WorldOffset{.x = *x, .y = *y, .z = *z};
}

[[nodiscard]] constexpr std::optional<WorldOffset> try_add(WorldOffset a, WorldOffset b) noexcept {
    const auto x = ws::checked_add(a.x, b.x);
    const auto y = ws::checked_add(a.y, b.y);
    const auto z = ws::checked_add(a.z, b.z);
    if (!x || !y || !z) {
        return std::nullopt;
    }
    return WorldOffset{.x = *x, .y = *y, .z = *z};
}

// Operators for values already known to be in range; overflow here is a bug and asserts.
[[nodiscard]] constexpr WorldPos operator+(WorldPos p, WorldOffset d) {
    const auto r = try_translate(p, d);
    WS_ASSERT(r.has_value(), "world position overflow");
    return *r;
}

[[nodiscard]] constexpr WorldOffset operator-(WorldPos to, WorldPos from) {
    const auto r = try_difference(to, from);
    WS_ASSERT(r.has_value(), "world offset overflow");
    return *r;
}

[[nodiscard]] constexpr WorldOffset operator+(WorldOffset a, WorldOffset b) {
    const auto r = try_add(a, b);
    WS_ASSERT(r.has_value(), "world offset overflow");
    return *r;
}

// Nearest unit, ties away from zero; nullopt for NaN, infinity or out of range.
[[nodiscard]] std::optional<std::int64_t> metres_to_units(double metres) noexcept;
[[nodiscard]] std::optional<WorldOffset> offset_from_metres(Vec3d metres) noexcept;
[[nodiscard]] std::optional<WorldPos> position_from_metres(Vec3d metres) noexcept;

// Exact while |units| <= 2^53 (2^37 m); beyond that rounds to the nearest double.
[[nodiscard]] double units_to_metres(std::int64_t units) noexcept;
[[nodiscard]] Vec3d to_metres(WorldOffset offset) noexcept;

// Position of `p` relative to `origin`, in metres: the form handed to floating-point consumers.
[[nodiscard]] std::optional<Vec3d> relative_metres(WorldPos p, WorldPos origin) noexcept;

} // namespace ws::spatial
