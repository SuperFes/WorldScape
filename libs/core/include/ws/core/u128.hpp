#pragma once

#include <bit>
#include <compare>
#include <cstdint>

namespace ws {

// Portable unsigned 128-bit value for keys and bit sets. Only bitwise operations, shifts and
// comparison: nothing here can overflow. Shifts by 128 or more yield zero, so callers never hit
// the undefined behaviour of shifting a builtin by its width.
struct U128 {
    std::uint64_t hi = 0;
    std::uint64_t lo = 0;

    [[nodiscard]] static constexpr U128 from(std::uint64_t value) noexcept {
        return U128{.hi = 0, .lo = value};
    }

    // Value with only bit `index` set; zero when index >= 128.
    [[nodiscard]] static constexpr U128 bit(unsigned index) noexcept {
        return U128::from(1) << index;
    }

    // Value with the low `count` bits set; all ones when count >= 128.
    [[nodiscard]] static constexpr U128 low_mask(unsigned count) noexcept {
        if (count >= 128) {
            return ~U128{};
        }
        return (U128::from(1) << count) - 1;
    }

    friend constexpr bool operator==(const U128&, const U128&) noexcept = default;
    friend constexpr std::strong_ordering operator<=>(const U128& a, const U128& b) noexcept {
        if (const auto order = a.hi <=> b.hi; std::is_neq(order)) {
            return order;
        }
        return a.lo <=> b.lo;
    }

    friend constexpr U128 operator|(U128 a, U128 b) noexcept {
        return U128{.hi = a.hi | b.hi, .lo = a.lo | b.lo};
    }
    friend constexpr U128 operator&(U128 a, U128 b) noexcept {
        return U128{.hi = a.hi & b.hi, .lo = a.lo & b.lo};
    }
    friend constexpr U128 operator^(U128 a, U128 b) noexcept {
        return U128{.hi = a.hi ^ b.hi, .lo = a.lo ^ b.lo};
    }
    friend constexpr U128 operator~(U128 a) noexcept { return U128{.hi = ~a.hi, .lo = ~a.lo}; }

    friend constexpr U128 operator<<(U128 a, unsigned shift) noexcept {
        if (shift >= 128) {
            return U128{};
        }
        if (shift >= 64) {
            return U128{.hi = a.lo << (shift - 64), .lo = 0};
        }
        if (shift == 0) {
            return a;
        }
        return U128{.hi = (a.hi << shift) | (a.lo >> (64 - shift)), .lo = a.lo << shift};
    }
    friend constexpr U128 operator>>(U128 a, unsigned shift) noexcept {
        if (shift >= 128) {
            return U128{};
        }
        if (shift >= 64) {
            return U128{.hi = 0, .lo = a.hi >> (shift - 64)};
        }
        if (shift == 0) {
            return a;
        }
        return U128{.hi = a.hi >> shift, .lo = (a.lo >> shift) | (a.hi << (64 - shift))};
    }

    // Modular subtraction, used only to build masks; wraps like any unsigned type.
    friend constexpr U128 operator-(U128 a, std::uint64_t b) noexcept {
        const std::uint64_t borrow = a.lo < b ? 1 : 0;
        return U128{.hi = a.hi - borrow, .lo = a.lo - b};
    }

    [[nodiscard]] constexpr bool test(unsigned index) const noexcept {
        return ((*this >> index).lo & 1U) != 0;
    }

    // Number of bits needed to represent the value: 0 for zero, else highest set bit + 1.
    [[nodiscard]] constexpr unsigned bit_width() const noexcept {
        if (hi != 0) {
            return 64U + static_cast<unsigned>(std::bit_width(hi));
        }
        return static_cast<unsigned>(std::bit_width(lo));
    }

    [[nodiscard]] constexpr bool is_zero() const noexcept { return hi == 0 && lo == 0; }
};

} // namespace ws
