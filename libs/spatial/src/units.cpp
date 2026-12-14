#include <ws/spatial/units.hpp>

#include <cmath>

namespace ws::spatial {

namespace {

// 2^63 is exactly representable; every double in [-2^63, 2^63) converts to int64 without UB.
constexpr double int64_limit = 9223372036854775808.0;

} // namespace

std::optional<std::int64_t> metres_to_units(double metres) noexcept {
    if (!std::isfinite(metres)) {
        return std::nullopt;
    }
    // Scaling by a power of two is exact, so only the final rounding can lose information.
    const double scaled = std::round(metres * static_cast<double>(units_per_metre));
    if (scaled < -int64_limit || scaled >= int64_limit) {
        return std::nullopt;
    }
    return static_cast<std::int64_t>(scaled);
}

std::optional<WorldOffset> offset_from_metres(Vec3d metres) noexcept {
    const auto x = metres_to_units(metres.x);
    const auto y = metres_to_units(metres.y);
    const auto z = metres_to_units(metres.z);
    if (!x || !y || !z) {
        return std::nullopt;
    }
    return WorldOffset{.x = *x, .y = *y, .z = *z};
}

std::optional<WorldPos> position_from_metres(Vec3d metres) noexcept {
    const auto offset = offset_from_metres(metres);
    if (!offset) {
        return std::nullopt;
    }
    return WorldPos{.x = offset->x, .y = offset->y, .z = offset->z};
}

double units_to_metres(std::int64_t units) noexcept {
    return static_cast<double>(units) / static_cast<double>(units_per_metre);
}

Vec3d to_metres(WorldOffset offset) noexcept {
    return Vec3d{.x = units_to_metres(offset.x),
                 .y = units_to_metres(offset.y),
                 .z = units_to_metres(offset.z)};
}

std::optional<Vec3d> relative_metres(WorldPos p, WorldPos origin) noexcept {
    const auto offset = try_difference(p, origin);
    if (!offset) {
        return std::nullopt;
    }
    return to_metres(*offset);
}

} // namespace ws::spatial
