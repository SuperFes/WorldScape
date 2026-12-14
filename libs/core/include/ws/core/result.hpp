#pragma once

#include <cstdint>
#include <expected>
#include <source_location>
#include <string>
#include <string_view>
#include <utility>

namespace ws {

enum class ErrorCode : std::uint8_t {
    Unknown,
    InvalidArgument,
    NotFound,
    AlreadyExists,
    OutOfRange,
    Overflow,
    Io,
    Parse,
    Unsupported,
    DependencyCycle,
    InitFailed,
    // Held by someone else for now; the same request may succeed later.
    Busy,
    // Stored or received data failed an integrity check.
    Corrupt,
};

[[nodiscard]] std::string_view to_string(ErrorCode code) noexcept;

struct Error {
    ErrorCode code = ErrorCode::Unknown;
    std::string message;
    std::source_location where = std::source_location::current();

    // "<code>: <message> (file:line)"
    [[nodiscard]] std::string describe() const;
};

template <typename T>
using Result = std::expected<T, Error>;
using Status = Result<void>;

[[nodiscard]] inline std::unexpected<Error>
make_error(ErrorCode code, std::string message,
           std::source_location where = std::source_location::current()) {
    return std::unexpected<Error>{
        Error{.code = code, .message = std::move(message), .where = where}};
}

} // namespace ws
