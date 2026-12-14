#pragma once

#include <ws/core/result.hpp>

#include <catch2/catch_tostring.hpp>

#include <expected>
#include <format>
#include <optional>
#include <source_location>
#include <stdexcept>
#include <utility>

namespace ws::testing {

// The value of an optional the test expects to be engaged. An empty one throws, which Catch2
// reports as a failure at the caller's line; unlike REQUIRE, static analysis can see the guard.
// Returns by value so the result never dangles from a temporary optional.
template <typename T>
[[nodiscard]] T unwrap(const std::optional<T>& value,
                       std::source_location where = std::source_location::current()) {
    if (!value.has_value()) {
        throw std::logic_error(
            std::format("unwrap of an empty optional at {}:{}", where.file_name(), where.line()));
    }
    return *value;
}

// The value of an expected the test expects to hold one; otherwise throws with the error's own
// description, where E provides describe(). Takes ownership so move-only values can be unwrapped.
template <typename T, typename E>
[[nodiscard]] T unwrap(std::expected<T, E>&& result,
                       std::source_location where = std::source_location::current()) {
    if (!result.has_value()) {
        throw std::logic_error(std::format("unwrap of an error at {}:{}: {}", where.file_name(),
                                           where.line(), result.error().describe()));
    }
    return *std::move(result);
}

} // namespace ws::testing

// Lets a failed CHECK or REQUIRE on a Result show the error instead of "{?}".
template <typename T>
struct Catch::StringMaker<ws::Result<T>> {
    static std::string convert(const ws::Result<T>& result) {
        return result.has_value() ? std::string{"ok"} : result.error().describe();
    }
};
