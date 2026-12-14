#pragma once

#include <array>
#include <cstdint>

// Sequential deterministic randomness. The standard library's engines are portable but its
// distributions are implementation-defined, so world code draws from here instead.
namespace ws::dmath {

// xoshiro256**: fast, 256 bits of state, passes BigCrush. Seeded through SplitMix64 so any seed,
// including 0, gives a well-mixed state.
class Rng {
public:
    explicit Rng(std::uint64_t seed) noexcept;

    [[nodiscard]] std::uint64_t next() noexcept;

    // [0, 1)
    [[nodiscard]] double uniform() noexcept;
    // [lo, hi)
    [[nodiscard]] double uniform(double lo, double hi) noexcept;
    // [0, n), unbiased; n must be positive.
    [[nodiscard]] std::uint64_t below(std::uint64_t n) noexcept;
    // [lo, hi], inclusive; lo <= hi.
    [[nodiscard]] std::int64_t between(std::int64_t lo, std::int64_t hi) noexcept;
    [[nodiscard]] bool chance(double probability) noexcept;
    // Standard normal (mean 0, deviation 1).
    [[nodiscard]] double normal() noexcept;

private:
    std::array<std::uint64_t, 4> state_{};
};

} // namespace ws::dmath
