#include <ws/core/log_sinks.hpp>

#include <cstdio>
#include <format>
#include <print>
#include <system_error>
#include <utility>

#if defined(_WIN32)
#include <io.h>
#include <windows.h>
#else
#include <unistd.h>
#endif

namespace ws::log {

namespace {

bool stderr_supports_colour() {
#if defined(_WIN32)
    if (_isatty(_fileno(stderr)) == 0) {
        return false;
    }
    HANDLE handle = GetStdHandle(STD_ERROR_HANDLE);
    DWORD mode = 0;
    if (handle == INVALID_HANDLE_VALUE || GetConsoleMode(handle, &mode) == 0) {
        return false;
    }
    return SetConsoleMode(handle, mode | ENABLE_VIRTUAL_TERMINAL_PROCESSING) != 0;
#else
    return isatty(fileno(stderr)) != 0;
#endif
}

std::string_view colour_for(Level level) noexcept {
    switch (level) {
    case Level::Trace:
        return "\x1b[90m";
    case Level::Debug:
        return "\x1b[36m";
    case Level::Info:
        return "";
    case Level::Warn:
        return "\x1b[33m";
    case Level::Error:
        return "\x1b[31m";
    case Level::Fatal:
        return "\x1b[1;41;97m";
    case Level::Off:
        return "";
    }
    return "";
}

} // namespace

ConsoleSink::ConsoleSink() : ConsoleSink(Options{}) {}

ConsoleSink::ConsoleSink(Options options) : options_(options), colour_(stderr_supports_colour()) {}

void ConsoleSink::write(const Record& record) {
    if (record.level < options_.min_level) {
        return;
    }
    const bool location = options_.location_from_warn && record.level >= Level::Warn;
    const std::string line = format_record(record, location);
    const std::string_view colour = colour_ ? colour_for(record.level) : std::string_view{};
    if (colour.empty()) {
        std::println(stderr, "{}", line);
    } else {
        std::println(stderr, "{}{}\x1b[0m", colour, line);
    }
}

void ConsoleSink::flush() {
    static_cast<void>(std::fflush(stderr));
}

Result<std::shared_ptr<FileSink>> FileSink::open(Options options) {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::create_directories(options.directory, ec);
    if (ec) {
        return make_error(ErrorCode::Io, std::format("cannot create log directory '{}': {}",
                                                     options.directory.string(), ec.message()));
    }

    const auto numbered = [&](std::size_t n) {
        return options.directory / std::format("{}.{}.log", options.stem, n);
    };
    const fs::path current = options.directory / std::format("{}.log", options.stem);

    if (options.keep > 0) {
        fs::remove(numbered(options.keep), ec);
        for (std::size_t n = options.keep; n > 1; --n) {
            if (fs::exists(numbered(n - 1), ec)) {
                fs::rename(numbered(n - 1), numbered(n), ec);
            }
        }
        if (fs::exists(current, ec)) {
            fs::rename(current, numbered(1), ec);
        }
    }

    std::ofstream stream(current, std::ios::out | std::ios::trunc);
    if (!stream) {
        return make_error(ErrorCode::Io,
                          std::format("cannot open log file '{}'", current.string()));
    }
    return std::make_shared<FileSink>(std::move(options), current, std::move(stream));
}

FileSink::FileSink(Options options, std::filesystem::path path, std::ofstream stream)
    : options_(std::move(options)), path_(std::move(path)), stream_(std::move(stream)) {}

void FileSink::write(const Record& record) {
    if (record.level < options_.min_level) {
        return;
    }
    stream_ << format_record(record, true) << '\n';
}

void FileSink::flush() {
    stream_.flush();
}

} // namespace ws::log
