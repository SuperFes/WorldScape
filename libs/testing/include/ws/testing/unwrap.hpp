#pragma once

#include <format>
#include <optional>
#include <source_location>
#include <stdexcept>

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

} // namespace ws::testing
