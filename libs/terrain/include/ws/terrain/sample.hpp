#pragma once

#include <cstdint>
#include <limits>

namespace ws::terrain {

// Signed distance to the surface in 1/256 of the sample spacing of the chunk holding it: negative
// inside solid, positive in open space. It saturates at about ±128 spacings, which bounds only how
// far from the surface a distance stays exact. The range is symmetric so negation never overflows.
using Distance = std::int16_t;
inline constexpr int distance_steps_per_spacing = 256;
inline constexpr Distance distance_max = std::numeric_limits<Distance>::max();
inline constexpr Distance distance_min = -distance_max;

// Quantizes a distance given in sample spacings, saturating at the representable range. The
// rounding is exact IEEE arithmetic, so equal inputs give equal samples on every platform.
[[nodiscard]] Distance quantize_distance(double spacings);
[[nodiscard]] constexpr double distance_spacings(Distance distance) noexcept {
    return static_cast<double>(distance) / distance_steps_per_spacing;
}

// Index into the material registry. Zero is open space (air, vacuum or whatever fills a planet's
// atmosphere); every solid has a non-zero id.
using MaterialId = std::uint16_t;
inline constexpr MaterialId material_none = 0;

struct Sample {
    Distance distance = distance_max;
    MaterialId material = material_none;

    friend constexpr bool operator==(const Sample&, const Sample&) noexcept = default;
};

// Far from any surface with nothing there; what an untouched chunk of sky holds.
inline constexpr Sample open_space{};

} // namespace ws::terrain
