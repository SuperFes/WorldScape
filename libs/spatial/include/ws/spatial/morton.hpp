#pragma once

#include <ws/core/assert.hpp>
#include <ws/core/u128.hpp>

#include <cstdint>

namespace ws::spatial {

// 3D Morton (Z-order) interleave of up to 42 bits per axis into 126 bits. Bit 3i holds x_i,
// bit 3i+1 holds y_i and bit 3i+2 holds z_i, so the lowest three bits are the octant within the
// parent: +x = 1, +y = 2, +z = 4.

inline constexpr unsigned morton_axis_bits = 42;

struct MortonAxes {
    std::uint64_t x = 0;
    std::uint64_t y = 0;
    std::uint64_t z = 0;

    friend constexpr bool operator==(const MortonAxes&, const MortonAxes&) noexcept = default;
};

namespace detail {

inline constexpr std::uint64_t mask21 = (std::uint64_t{1} << 21U) - 1;
inline constexpr std::uint64_t mask63 = (std::uint64_t{1} << 63U) - 1;

// Moves bit i of the low 21 bits to bit 3i.
[[nodiscard]] constexpr std::uint64_t spread21(std::uint64_t v) noexcept {
    v &= mask21;
    v = (v | (v << 32U)) & 0x001F00000000FFFFULL;
    v = (v | (v << 16U)) & 0x001F0000FF0000FFULL;
    v = (v | (v << 8U)) & 0x100F00F00F00F00FULL;
    v = (v | (v << 4U)) & 0x10C30C30C30C30C3ULL;
    v = (v | (v << 2U)) & 0x1249249249249249ULL;
    return v;
}

// Inverse of spread21: gathers bits 0, 3, 6, ... into the low 21 bits.
[[nodiscard]] constexpr std::uint64_t compact21(std::uint64_t v) noexcept {
    v &= 0x1249249249249249ULL;
    v = (v ^ (v >> 2U)) & 0x10C30C30C30C30C3ULL;
    v = (v ^ (v >> 4U)) & 0x100F00F00F00F00FULL;
    v = (v ^ (v >> 8U)) & 0x001F0000FF0000FFULL;
    v = (v ^ (v >> 16U)) & 0x001F00000000FFFFULL;
    v = (v ^ (v >> 32U)) & mask21;
    return v;
}

[[nodiscard]] constexpr std::uint64_t interleave63(std::uint64_t x, std::uint64_t y,
                                                   std::uint64_t z) noexcept {
    return spread21(x) | (spread21(y) << 1U) | (spread21(z) << 2U);
}

} // namespace detail

// Each axis must be below 2^42; a wider value is a caller bug.
[[nodiscard]] constexpr U128 morton_encode(MortonAxes a) {
    constexpr std::uint64_t limit = std::uint64_t{1} << morton_axis_bits;
    const bool fits = a.x < limit && a.y < limit && a.z < limit;
    WS_ASSERT(fits, "morton axis exceeds 42 bits");
    const std::uint64_t low = detail::interleave63(a.x, a.y, a.z);
    const std::uint64_t high = detail::interleave63(a.x >> 21U, a.y >> 21U, a.z >> 21U);
    return U128::from(low) | (U128::from(high) << 63U);
}

// Bits above 125 are ignored.
[[nodiscard]] constexpr MortonAxes morton_decode(U128 code) noexcept {
    const std::uint64_t low = code.lo & detail::mask63;
    const std::uint64_t high = (code >> 63U).lo & detail::mask63;
    const auto axis = [&](unsigned shift) {
        return detail::compact21(low >> shift) | (detail::compact21(high >> shift) << 21U);
    };
    return MortonAxes{.x = axis(0), .y = axis(1), .z = axis(2)};
}

} // namespace ws::spatial
