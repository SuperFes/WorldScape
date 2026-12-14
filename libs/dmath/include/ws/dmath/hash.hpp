#pragma once

#include <array>
#include <concepts>
#include <cstdint>
#include <string_view>

// Stateless hashing for position-keyed randomness: the same inputs give the same bits on every
// machine, in any evaluation order, which is what lets any part of a world be generated alone.
namespace ws::dmath {

// SplitMix64's finalizer: a bijection on 64 bits with full avalanche.
[[nodiscard]] constexpr std::uint64_t mix64(std::uint64_t x) noexcept {
    x ^= x >> 30U;
    x *= 0xbf58476d1ce4e5b9ULL;
    x ^= x >> 27U;
    x *= 0x94d049bb133111ebULL;
    x ^= x >> 31U;
    return x;
}

// Hash of a seed and a sequence of integers; order matters. Signed values hash by their two's
// complement bits.
template <std::integral... Values>
[[nodiscard]] constexpr std::uint64_t hash(std::uint64_t seed, Values... values) noexcept {
    const std::array<std::uint64_t, sizeof...(Values)> words{static_cast<std::uint64_t>(values)...};
    std::uint64_t h = mix64(seed);
    for (const std::uint64_t word : words) {
        h = mix64(h + (word * 0x9e3779b97f4a7c15ULL));
    }
    return h;
}

// A seed for one named purpose, so subsystems drawing from the same world seed never share a
// stream: derive(world_seed, "tectonics.plates").
[[nodiscard]] constexpr std::uint64_t derive(std::uint64_t seed,
                                             std::string_view purpose) noexcept {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (const char c : purpose) {
        h = (h ^ static_cast<std::uint8_t>(c)) * 0x100000001b3ULL;
    }
    return hash(seed, h);
}

// Top 53 bits as a double in [0, 1); exact, every value equally likely.
[[nodiscard]] constexpr double unit_double(std::uint64_t bits) noexcept {
    return static_cast<double>(bits >> 11U) * 0x1p-53;
}

// [-1, 1), symmetric about zero.
[[nodiscard]] constexpr double signed_unit_double(std::uint64_t bits) noexcept {
    return (unit_double(bits) * 2.0) - 1.0;
}

} // namespace ws::dmath
