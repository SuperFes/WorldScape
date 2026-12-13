#pragma once

#include <concepts>
#include <limits>
#include <optional>
#include <utility>

namespace ws {

// Integer arithmetic that reports overflow instead of wrapping. Sizes, offsets and spatial keys go
// through these so a bad input becomes an error rather than an out-of-bounds index.

#if defined(_MSC_VER) && !defined(__clang__)
namespace detail {
template <std::integral T>
constexpr bool add_overflows(T a, T b) noexcept {
    using L = std::numeric_limits<T>;
    if constexpr (std::is_signed_v<T>) {
        return (b > 0 && a > L::max() - b) || (b < 0 && a < L::min() - b);
    } else {
        return a > L::max() - b;
    }
}
template <std::integral T>
constexpr bool sub_overflows(T a, T b) noexcept {
    using L = std::numeric_limits<T>;
    if constexpr (std::is_signed_v<T>) {
        return (b < 0 && a > L::max() + b) || (b > 0 && a < L::min() + b);
    } else {
        return a < b;
    }
}
template <std::integral T>
constexpr bool mul_overflows(T a, T b) noexcept {
    using L = std::numeric_limits<T>;
    if (a == 0 || b == 0) {
        return false;
    }
    if constexpr (std::is_signed_v<T>) {
        if (a == -1) {
            return b == L::min();
        }
        if (b == -1) {
            return a == L::min();
        }
        if (a > 0) {
            return b > 0 ? a > L::max() / b : b < L::min() / a;
        }
        return b > 0 ? a < L::min() / b : a < L::max() / b;
    } else {
        return a > L::max() / b;
    }
}
} // namespace detail
#endif

template <std::integral T>
[[nodiscard]] constexpr std::optional<T> checked_add(T a, T b) noexcept {
#if defined(_MSC_VER) && !defined(__clang__)
    if (detail::add_overflows(a, b)) {
        return std::nullopt;
    }
    return static_cast<T>(a + b);
#else
    T out{};
    if (__builtin_add_overflow(a, b, &out)) {
        return std::nullopt;
    }
    return out;
#endif
}

template <std::integral T>
[[nodiscard]] constexpr std::optional<T> checked_sub(T a, T b) noexcept {
#if defined(_MSC_VER) && !defined(__clang__)
    if (detail::sub_overflows(a, b)) {
        return std::nullopt;
    }
    return static_cast<T>(a - b);
#else
    T out{};
    if (__builtin_sub_overflow(a, b, &out)) {
        return std::nullopt;
    }
    return out;
#endif
}

template <std::integral T>
[[nodiscard]] constexpr std::optional<T> checked_mul(T a, T b) noexcept {
#if defined(_MSC_VER) && !defined(__clang__)
    if (detail::mul_overflows(a, b)) {
        return std::nullopt;
    }
    return static_cast<T>(a * b);
#else
    T out{};
    if (__builtin_mul_overflow(a, b, &out)) {
        return std::nullopt;
    }
    return out;
#endif
}

// Value-preserving conversion between integer types; nullopt when the value doesn't fit.
template <std::integral To, std::integral From>
[[nodiscard]] constexpr std::optional<To> checked_cast(From value) noexcept {
    if (!std::in_range<To>(value)) {
        return std::nullopt;
    }
    return static_cast<To>(value);
}

} // namespace ws
