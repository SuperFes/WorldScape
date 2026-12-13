#include <ws/core/log.hpp>

#include <algorithm>
#include <cctype>
#include <print>
#include <ranges>
#include <stop_token>
#include <utility>

namespace ws::log {

namespace {

// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::atomic<std::uint32_t> next_thread_id{1};

struct ThreadIdentity {
    std::uint32_t id = next_thread_id.fetch_add(1, std::memory_order_relaxed);
    std::string name;
};

ThreadIdentity& this_thread() {
    thread_local ThreadIdentity identity;
    return identity;
}

enum class DefaultState : std::uint8_t { Unborn, Alive, Destroyed };
// Outlives the default logger so late records during static teardown can still be routed.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
constinit std::atomic<DefaultState> default_state{DefaultState::Unborn};

bool default_destroyed() noexcept {
    return default_state.load(std::memory_order_acquire) == DefaultState::Destroyed;
}

bool iequals(std::string_view a, std::string_view b) noexcept {
    return std::ranges::equal(a, b, [](char x, char y) {
        return std::tolower(static_cast<unsigned char>(x)) ==
               std::tolower(static_cast<unsigned char>(y));
    });
}

} // namespace

std::string_view to_string(Level level) noexcept {
    switch (level) {
    case Level::Trace:
        return "trace";
    case Level::Debug:
        return "debug";
    case Level::Info:
        return "info";
    case Level::Warn:
        return "warn";
    case Level::Error:
        return "error";
    case Level::Fatal:
        return "fatal";
    case Level::Off:
        return "off";
    }
    return "off";
}

bool parse_level(std::string_view text, Level& out) noexcept {
    for (auto level : {Level::Trace, Level::Debug, Level::Info, Level::Warn, Level::Error,
                       Level::Fatal, Level::Off}) {
        if (iequals(text, to_string(level))) {
            out = level;
            return true;
        }
    }
    return false;
}

std::string format_record(const Record& record, bool with_location) {
    using namespace std::chrono;
    const auto wall = floor<milliseconds>(record.wall);
    const double uptime = duration<double>(record.uptime).count();
    std::string level{to_string(record.level)};
    std::ranges::transform(level, level.begin(),
                           [](char c) { return static_cast<char>(std::toupper(c)); });

    std::string thread = record.thread_name.empty()
                             ? std::format("{}", record.thread_id)
                             : std::format("{} {}", record.thread_id, record.thread_name);
    std::string line = std::format("{:%F %T}Z +{:.3f}s {:<5} [{}] <{}> {}", wall, uptime, level,
                                   record.channel_name, thread, record.text);
    if (with_location) {
        std::string_view file = record.where.file_name();
        if (const auto slash = file.find_last_of("/\\"); slash != std::string_view::npos) {
            file = file.substr(slash + 1);
        }
        line += std::format(" @ {}:{}", file, record.where.line());
    }
    return line;
}

void set_thread_name(std::string name) {
    this_thread().name = std::move(name);
}

Logger::Logger() : Logger(Options{}) {}

Logger::Logger(Options options)
    : options_(options), start_(std::chrono::steady_clock::now()),
      default_level_(options.default_level) {
    for (auto& level : channel_levels_) {
        level.store(options_.default_level, std::memory_order_relaxed);
    }
    channel_names_.front() = "general";
    channel_count_.store(1, std::memory_order_release);
    if (options_.async) {
        worker_ = std::jthread([this](const std::stop_token& stop) { run(stop); });
    }
}

Logger::~Logger() {
    flush();
    if (worker_.joinable()) {
        worker_.request_stop();
        queue_ready_.notify_all();
        worker_.join();
    }
}

ChannelId Logger::channel(std::string_view name) {
    bool warn_full = false;
    {
        const std::scoped_lock lock(channels_mutex_);
        const std::size_t count = channel_count_.load(std::memory_order_relaxed);
        for (std::size_t i = 0; i < count; ++i) {
            if (channel_names_.at(i) == name) {
                return ChannelId{static_cast<std::uint16_t>(i)};
            }
        }
        if (count < max_channels) {
            channel_names_.at(count) = std::string(name);
            channel_levels_.at(count).store(default_level_.load(std::memory_order_relaxed),
                                            std::memory_order_relaxed);
            channel_count_.store(count + 1, std::memory_order_release);
            return ChannelId{static_cast<std::uint16_t>(count)};
        }
        warn_full = !std::exchange(overflow_warned_, true);
    }
    if (warn_full) {
        submit(Level::Warn, general, std::source_location::current(),
               std::format("channel table full ({}); '{}' and later channels log as general",
                           max_channels, name));
    }
    return general;
}

std::string Logger::channel_name(ChannelId id) const {
    const std::scoped_lock lock(channels_mutex_);
    if (id.index >= channel_count_.load(std::memory_order_relaxed)) {
        return "general";
    }
    return channel_names_.at(id.index);
}

std::vector<std::string> Logger::channel_names() const {
    const std::scoped_lock lock(channels_mutex_);
    const std::size_t count = channel_count_.load(std::memory_order_relaxed);
    return channel_names_ | std::views::take(count) | std::ranges::to<std::vector>();
}

void Logger::set_level(ChannelId id, Level level) noexcept {
    if (id.index < max_channels) {
        channel_levels_.at(id.index).store(level, std::memory_order_relaxed);
    }
}

void Logger::set_level(Level level) noexcept {
    default_level_.store(level, std::memory_order_relaxed);
    for (auto& entry : channel_levels_) {
        entry.store(level, std::memory_order_relaxed);
    }
}

Level Logger::level(ChannelId id) const noexcept {
    if (id.index >= max_channels) {
        return Level::Off;
    }
    return channel_levels_.at(id.index).load(std::memory_order_relaxed);
}

bool Logger::enabled(ChannelId id, Level level) const noexcept {
    const Level threshold = this->level(id);
    return level != Level::Off && threshold != Level::Off && level >= threshold;
}

void Logger::add_sink(std::shared_ptr<Sink> sink) {
    if (!sink) {
        return;
    }
    const std::scoped_lock lock(sink_mutex_);
    sinks_.push_back(std::move(sink));
}

void Logger::remove_sink(const std::shared_ptr<Sink>& sink) {
    flush();
    const std::scoped_lock lock(sink_mutex_);
    std::erase(sinks_, sink);
}

void Logger::submit(Level level, ChannelId channel, std::source_location where, std::string text) {
    const auto& identity = this_thread();
    Record record{
        .sequence = 0,
        .level = level,
        .channel = channel,
        .channel_name = channel_name(channel),
        .thread_id = identity.id,
        .thread_name = identity.name,
        .wall = std::chrono::system_clock::now(),
        .uptime = std::chrono::steady_clock::now() - start_,
        .where = where,
        .text = std::move(text),
    };
    submitted_.fetch_add(1, std::memory_order_relaxed);

    if (!options_.async) {
        std::vector<Record> batch;
        {
            const std::scoped_lock lock(queue_mutex_);
            record.sequence = next_sequence_++;
        }
        batch.push_back(std::move(record));
        deliver(batch);
        return;
    }

    {
        const std::scoped_lock lock(queue_mutex_);
        if (level < Level::Error && pending_.size() >= options_.max_pending) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        record.sequence = next_sequence_++;
        pending_.push_back(std::move(record));
    }
    queue_ready_.notify_one();
    if (level == Level::Fatal) {
        flush();
    }
}

void Logger::flush() {
    if (options_.async && worker_.joinable()) {
        std::unique_lock lock(queue_mutex_);
        const std::uint64_t target = next_sequence_ - 1;
        queue_ready_.notify_one();
        delivered_.wait(lock, [&] { return delivered_sequence_ >= target; });
    }
    const std::scoped_lock lock(sink_mutex_);
    for (const auto& sink : sinks_) {
        sink->flush();
    }
}

std::vector<Record> Logger::recent() const {
    const std::scoped_lock lock(sink_mutex_);
    return {ring_.begin(), ring_.end()};
}

std::uint64_t Logger::dropped() const noexcept {
    return dropped_.load(std::memory_order_relaxed);
}

std::uint64_t Logger::submitted() const noexcept {
    return submitted_.load(std::memory_order_relaxed);
}

void Logger::run(const std::stop_token& stop) {
    set_thread_name("log");
    std::vector<Record> batch;
    while (true) {
        {
            std::unique_lock lock(queue_mutex_);
            queue_ready_.wait(lock, stop, [&] { return !pending_.empty(); });
            if (pending_.empty() && stop.stop_requested()) {
                return;
            }
            batch.swap(pending_);
        }
        const std::uint64_t last = batch.empty() ? 0 : batch.back().sequence;
        deliver(batch);
        batch.clear();
        {
            const std::scoped_lock lock(queue_mutex_);
            delivered_sequence_ = std::max(delivered_sequence_, last);
        }
        delivered_.notify_all();
    }
}

void Logger::deliver(std::vector<Record>& batch) {
    const std::scoped_lock lock(sink_mutex_);
    for (auto& record : batch) {
        for (const auto& sink : sinks_) {
            sink->write(record);
        }
        if (record.level >= Level::Error) {
            for (const auto& sink : sinks_) {
                sink->flush();
            }
        }
        if (options_.ring_capacity > 0) {
            if (ring_.size() >= options_.ring_capacity) {
                ring_.pop_front();
            }
            ring_.push_back(std::move(record));
        }
    }
}

namespace {

struct DefaultLogger {
    Logger logger;
    DefaultLogger() { default_state.store(DefaultState::Alive, std::memory_order_release); }
    DefaultLogger(const DefaultLogger&) = delete;
    DefaultLogger& operator=(const DefaultLogger&) = delete;
    DefaultLogger(DefaultLogger&&) = delete;
    DefaultLogger& operator=(DefaultLogger&&) = delete;
    ~DefaultLogger() { default_state.store(DefaultState::Destroyed, std::memory_order_release); }
};

} // namespace

Logger& default_logger() {
    static DefaultLogger instance;
    return instance.logger;
}

ChannelId channel(std::string_view name) {
    return default_logger().channel(name);
}

namespace detail {

void submit_default(Level level, ChannelId channel, std::source_location where, std::string text) {
    if (default_destroyed()) {
        std::println(stderr, "[{}] {} @ {}:{}", to_string(level), text, where.file_name(),
                     where.line());
        return;
    }
    default_logger().submit(level, channel, where, std::move(text));
}

bool default_enabled(ChannelId channel, Level level) noexcept {
    if (default_destroyed()) {
        return level >= Level::Warn && level != Level::Off;
    }
    return default_logger().enabled(channel, level);
}

} // namespace detail

} // namespace ws::log
