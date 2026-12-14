#include <ws/spatial/neighbours.hpp>

#include <ws/core/checked.hpp>

#include <utility>

namespace ws::spatial {

namespace {

// Coordinates are below 2^42, so they always fit in int64 and the bound check is exact.
std::optional<std::uint64_t> shift_axis(std::uint64_t value, std::int64_t delta,
                                        std::uint64_t extent) noexcept {
    const auto moved = ws::checked_add(static_cast<std::int64_t>(value), delta);
    if (!moved || *moved < 0 || std::cmp_greater_equal(*moved, extent)) {
        return std::nullopt;
    }
    return static_cast<std::uint64_t>(*moved);
}

} // namespace

std::optional<CellKey> offset_cell(CellKey key, CellStep step) noexcept {
    const CellCoord c = key.coord();
    const std::uint64_t extent = std::uint64_t{1} << c.depth;
    const auto x = shift_axis(c.x, step.dx, extent);
    const auto y = shift_axis(c.y, step.dy, extent);
    const auto z = shift_axis(c.z, step.dz, extent);
    if (!x || !y || !z) {
        return std::nullopt;
    }
    return CellKey::from_coord(CellCoord{.depth = c.depth, .x = *x, .y = *y, .z = *z});
}

} // namespace ws::spatial
