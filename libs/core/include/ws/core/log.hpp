#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <format>
#include <memory>
#include <mutex>
#include <source_location>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

namespace ws::log {

enum class Level : std::uint8_t { Trace, Debug, Info, Warn, Error, Fatal, Off };

[[nodiscard]] std::string_view to_string(Level level) noexcept;
// Accepts the names to_string produces, case-insensitively.
[[nodiscard]] bool parse_level(std::string_view text, Level& out) noexcept;

// Index of a named channel within one Logger. Channel 0 is always "general".
struct ChannelId {
    std::uint16_t index = 0;
    friend bool operator==(ChannelId, ChannelId) = default;
};

struct Record {
    std::uint64_t sequence = 0;
    Level level = Level::Info;
    ChannelId channel;
    std::string channel_name;
    std::uint32_t thread_id = 0;
    std::string thread_name;
    std::chrono::system_clock::time_point wall;
    std::chrono::nanoseconds uptime{};
    std::source_location where;
    std::string text;
};

// "2026-12-13 22:55:01.123Z +12.345s WARN  [world] <3 render> text @ file.cpp:42"
[[nodiscard]] std::string format_record(const Record& record, bool with_location);

// Destinations are open at runtime (console, files, editor panes, network), so this is virtual;
// it is called once per record, never in a hot loop. The Logger serialises all calls to a sink.
class Sink {
public:
    Sink() = default;
    Sink(const Sink&) = delete;
    Sink& operator=(const Sink&) = delete;
    Sink(Sink&&) = delete;
    Sink& operator=(Sink&&) = delete;
    virtual ~Sink() = default;

    virtual void write(const Record& record) = 0;
    virtual void flush() {}
};

// Names the calling thread in every record it logs.
void set_thread_name(std::string name);

class Logger {
public:
    static constexpr std::size_t max_channels = 256;

    struct Options {
        // Records are formatted on the calling thread and written to sinks on a worker.
        bool async = true;
        // Most recent records kept in memory for reports and crash dumps.
        std::size_t ring_capacity = 4096;
        // Below Error, records beyond this many waiting are dropped and counted.
        std::size_t max_pending = 65536;
        Level default_level = Level::Info;
    };

    Logger();
    explicit Logger(Options options);
    Logger(const Logger&) = delete;
    Logger& operator=(const Logger&) = delete;
    Logger(Logger&&) = delete;
    Logger& operator=(Logger&&) = delete;
    ~Logger();

    // Returns the existing channel of that name or registers it. When the table is full the
    // channel falls back to "general" and a warning is logged once.
    ChannelId channel(std::string_view name);
    [[nodiscard]] std::string channel_name(ChannelId id) const;
    [[nodiscard]] std::vector<std::string> channel_names() const;

    void set_level(ChannelId id, Level level) noexcept;
    // Sets every channel, and the level new channels start at.
    void set_level(Level level) noexcept;
    [[nodiscard]] Level level(ChannelId id) const noexcept;
    [[nodiscard]] bool enabled(ChannelId id, Level level) const noexcept;

    void add_sink(std::shared_ptr<Sink> sink);
    // Delivers everything already submitted, then detaches the sink.
    void remove_sink(const std::shared_ptr<Sink>& sink);

    void submit(Level level, ChannelId channel, std::source_location where, std::string text);
    // Returns once every record submitted before the call has reached every sink.
    void flush();

    [[nodiscard]] std::vector<Record> recent() const;
    [[nodiscard]] std::uint64_t dropped() const noexcept;
    [[nodiscard]] std::uint64_t submitted() const noexcept;

private:
    void run(const std::stop_token& stop);
    void deliver(std::vector<Record>& batch);

    Options options_;
    std::chrono::steady_clock::time_point start_;

    mutable std::mutex channels_mutex_;
    std::array<std::string, max_channels> channel_names_;
    std::array<std::atomic<Level>, max_channels> channel_levels_;
    std::atomic<std::size_t> channel_count_{0};
    std::atomic<Level> default_level_;
    bool overflow_warned_ = false;

    // Guards sinks_, ring_ and delivery so sinks are never called concurrently.
    mutable std::mutex sink_mutex_;
    std::vector<std::shared_ptr<Sink>> sinks_;
    std::deque<Record> ring_;

    std::mutex queue_mutex_;
    std::condition_variable_any queue_ready_;
    std::condition_variable delivered_;
    std::vector<Record> pending_;
    std::uint64_t next_sequence_ = 1;
    std::uint64_t delivered_sequence_ = 0;
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<std::uint64_t> submitted_{0};

    std::jthread worker_;
};

// Process-wide logger used by the free functions below. Records logged after it is destroyed go
// straight to stderr.
Logger& default_logger();
[[nodiscard]] ChannelId channel(std::string_view name);
inline constexpr ChannelId general{0};

// A format string that also captures where it was written, so the call site needs no macro.
template <typename... Args>
struct FormatAt {
    std::format_string<Args...> fmt;
    std::source_location where;

    template <typename T>
        requires std::convertible_to<const T&, std::string_view>
    consteval FormatAt(const T& text, // NOLINT(google-explicit-constructor)
                       std::source_location loc = std::source_location::current())
        : fmt(text), where(loc) {}
};

template <typename... Args>
using FormatHere = FormatAt<std::type_identity_t<Args>...>;

namespace detail {
void submit_default(Level level, ChannelId channel, std::source_location where, std::string text);
[[nodiscard]] bool default_enabled(ChannelId channel, Level level) noexcept;
} // namespace detail

template <typename... Args>
void write(Level level, ChannelId channel, FormatHere<Args...> fmt, Args&&... args) {
    if (!detail::default_enabled(channel, level)) {
        return;
    }
    detail::submit_default(level, channel, fmt.where,
                           std::format(fmt.fmt, std::forward<Args>(args)...));
}

template <typename... Args>
void trace(ChannelId channel, FormatHere<Args...> fmt, Args&&... args) {
    write<Args...>(Level::Trace, channel, fmt, std::forward<Args>(args)...);
}
template <typename... Args>
void debug(ChannelId channel, FormatHere<Args...> fmt, Args&&... args) {
    write<Args...>(Level::Debug, channel, fmt, std::forward<Args>(args)...);
}
template <typename... Args>
void info(ChannelId channel, FormatHere<Args...> fmt, Args&&... args) {
    write<Args...>(Level::Info, channel, fmt, std::forward<Args>(args)...);
}
template <typename... Args>
void warn(ChannelId channel, FormatHere<Args...> fmt, Args&&... args) {
    write<Args...>(Level::Warn, channel, fmt, std::forward<Args>(args)...);
}
template <typename... Args>
void error(ChannelId channel, FormatHere<Args...> fmt, Args&&... args) {
    write<Args...>(Level::Error, channel, fmt, std::forward<Args>(args)...);
}
// Logs and flushes every sink before returning; the caller decides whether to stop.
template <typename... Args>
void fatal(ChannelId channel, FormatHere<Args...> fmt, Args&&... args) {
    write<Args...>(Level::Fatal, channel, fmt, std::forward<Args>(args)...);
}

} // namespace ws::log
