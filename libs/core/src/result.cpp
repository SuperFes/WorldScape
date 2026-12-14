#include <ws/core/result.hpp>

#include <format>

namespace ws {

std::string_view to_string(ErrorCode code) noexcept {
    switch (code) {
    case ErrorCode::Unknown:
        return "unknown";
    case ErrorCode::InvalidArgument:
        return "invalid argument";
    case ErrorCode::NotFound:
        return "not found";
    case ErrorCode::AlreadyExists:
        return "already exists";
    case ErrorCode::OutOfRange:
        return "out of range";
    case ErrorCode::Overflow:
        return "overflow";
    case ErrorCode::Io:
        return "i/o";
    case ErrorCode::Parse:
        return "parse";
    case ErrorCode::Unsupported:
        return "unsupported";
    case ErrorCode::DependencyCycle:
        return "dependency cycle";
    case ErrorCode::InitFailed:
        return "init failed";
    case ErrorCode::Busy:
        return "busy";
    case ErrorCode::Corrupt:
        return "corrupt";
    }
    return "unknown";
}

std::string Error::describe() const {
    return std::format("{}: {} ({}:{})", to_string(code), message, where.file_name(), where.line());
}

} // namespace ws
