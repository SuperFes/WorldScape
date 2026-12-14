#include <ws/core/log.hpp>

#include <ws/core/log_sinks.hpp>

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace {

using ws::log::Level;
using ws::log::Logger;
using ws::log::Record;

class CaptureSink final : public ws::log::Sink {
public:
    void write(const Record& record) override { records.push_back(record); }
    void flush() override { ++flushes; }

    std::vector<Record> records;
    int flushes = 0;
};

Logger::Options sync_options() {
    Logger::Options options;
    options.async = false;
    options.default_level = Level::Trace;
    return options;
}

class TempDir {
public:
    TempDir() {
        std::random_device device;
        path_ = std::filesystem::temp_directory_path() /
                std::format("ws-log-test-{:016x}", (std::uint64_t{device()} << 32U) | device());
        std::filesystem::create_directories(path_);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    TempDir(TempDir&&) = delete;
    TempDir& operator=(TempDir&&) = delete;
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

std::string read_file(const std::filesystem::path& path) {
    std::ifstream in(path);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

} // namespace

TEST_CASE("levels round-trip through text", "[core][log]") {
    Level level = Level::Off;
    CHECK(ws::log::parse_level("WARN", level));
    CHECK(level == Level::Warn);
    CHECK(ws::log::parse_level("trace", level));
    CHECK(level == Level::Trace);
    CHECK_FALSE(ws::log::parse_level("loud", level));
}

TEST_CASE("channels are registered once and keep their names", "[core][log]") {
    Logger logger(sync_options());
    const auto world = logger.channel("world");
    const auto render = logger.channel("render");
    CHECK(logger.channel("world") == world);
    CHECK_FALSE(world == render);
    CHECK(logger.channel_name(world) == "world");
    CHECK(logger.channel_name(ws::log::general) == "general");
    CHECK(logger.channel_names() == std::vector<std::string>{"general", "world", "render"});
}

TEST_CASE("per-channel levels filter records", "[core][log]") {
    Logger logger(sync_options());
    const auto world = logger.channel("world");
    logger.set_level(world, Level::Warn);
    CHECK_FALSE(logger.enabled(world, Level::Info));
    CHECK(logger.enabled(world, Level::Error));
    CHECK(logger.enabled(ws::log::general, Level::Trace));

    logger.set_level(Level::Off);
    CHECK_FALSE(logger.enabled(ws::log::general, Level::Fatal));
    CHECK(logger.level(logger.channel("later")) == Level::Off);
}

TEST_CASE("a full channel table falls back to general", "[core][log]") {
    Logger logger(sync_options());
    for (std::size_t i = 1; i < Logger::max_channels; ++i) {
        logger.channel(std::format("c{}", i));
    }
    auto sink = std::make_shared<CaptureSink>();
    logger.add_sink(sink);
    CHECK(logger.channel("one-too-many") == ws::log::general);
    REQUIRE(sink->records.size() == 1);
    CHECK(sink->records.front().level == Level::Warn);
}

TEST_CASE("records carry their origin", "[core][log]") {
    Logger logger(sync_options());
    auto sink = std::make_shared<CaptureSink>();
    logger.add_sink(sink);
    const auto world = logger.channel("world");

    ws::log::set_thread_name("tester");
    logger.submit(Level::Info, world, std::source_location::current(), "hello");
    ws::log::set_thread_name("");

    REQUIRE(sink->records.size() == 1);
    const Record& record = sink->records.front();
    CHECK(record.text == "hello");
    CHECK(record.channel_name == "world");
    CHECK(record.thread_name == "tester");
    CHECK(record.thread_id > 0);
    CHECK(std::string_view(record.where.file_name()).ends_with("log_tests.cpp"));

    const std::string line = ws::log::format_record(record, true);
    CHECK(line.contains("INFO  [world] <"));
    CHECK(line.contains(" tester> hello @ log_tests.cpp:"));
    CHECK_FALSE(ws::log::format_record(record, false).contains(" @ "));
}

TEST_CASE("errors flush sinks immediately", "[core][log]") {
    Logger logger(sync_options());
    auto sink = std::make_shared<CaptureSink>();
    logger.add_sink(sink);
    logger.submit(Level::Info, ws::log::general, std::source_location::current(), "a");
    CHECK(sink->flushes == 0);
    logger.submit(Level::Error, ws::log::general, std::source_location::current(), "b");
    CHECK(sink->flushes == 1);
}

TEST_CASE("the ring keeps the most recent records", "[core][log]") {
    auto options = sync_options();
    options.ring_capacity = 3;
    Logger logger(options);
    for (int i = 0; i < 5; ++i) {
        logger.submit(Level::Info, ws::log::general, std::source_location::current(),
                      std::to_string(i));
    }
    const auto recent = logger.recent();
    REQUIRE(recent.size() == 3);
    CHECK(recent.at(0).text == "2");
    CHECK(recent.at(2).text == "4");
    CHECK(recent.at(2).sequence == 5);
}

TEST_CASE("async logging delivers every record from every thread in order", "[core][log]") {
    Logger::Options options;
    options.default_level = Level::Trace;
    options.ring_capacity = 0;
    Logger logger(options);
    auto sink = std::make_shared<CaptureSink>();
    logger.add_sink(sink);

    constexpr std::size_t threads = 4;
    constexpr std::size_t per_thread = 500;
    {
        std::vector<std::jthread> workers;
        workers.reserve(threads);
        for (std::size_t t = 0; t < threads; ++t) {
            workers.emplace_back([&logger, t] {
                for (std::size_t i = 0; i < per_thread; ++i) {
                    logger.submit(Level::Debug, ws::log::general, std::source_location::current(),
                                  std::format("{}:{}", t, i));
                }
            });
        }
    }
    logger.flush();

    REQUIRE(sink->records.size() == threads * per_thread);
    for (std::size_t i = 1; i < sink->records.size(); ++i) {
        CHECK(sink->records.at(i).sequence > sink->records.at(i - 1).sequence);
    }
    CHECK(logger.dropped() == 0);
    CHECK(logger.submitted() == threads * per_thread);
}

TEST_CASE("a full queue drops below Error and keeps errors", "[core][log]") {
    Logger::Options options;
    options.max_pending = 0;
    Logger logger(options);
    auto sink = std::make_shared<CaptureSink>();
    logger.add_sink(sink);
    logger.submit(Level::Info, ws::log::general, std::source_location::current(), "lost");
    logger.submit(Level::Error, ws::log::general, std::source_location::current(), "kept");
    logger.flush();
    REQUIRE(sink->records.size() == 1);
    CHECK(sink->records.front().text == "kept");
    CHECK(logger.dropped() == 1);
}

TEST_CASE("the file sink writes located lines and rotates old runs", "[core][log]") {
    const TempDir dir;
    const ws::log::FileSink::Options file_options{
        .directory = dir.path(), .stem = "test", .keep = 2};

    for (int run = 0; run < 4; ++run) {
        auto sink = ws::log::FileSink::open(file_options);
        REQUIRE(sink);
        Logger logger(sync_options());
        logger.add_sink(*sink);
        logger.submit(Level::Info, ws::log::general, std::source_location::current(),
                      std::format("run {}", run));
        logger.flush();
    }

    const auto current = read_file(dir.path() / "test.log");
    CHECK(current.contains("run 3 @ log_tests.cpp:"));
    CHECK(read_file(dir.path() / "test.1.log").contains("run 2"));
    CHECK(read_file(dir.path() / "test.2.log").contains("run 1"));
    CHECK_FALSE(std::filesystem::exists(dir.path() / "test.3.log"));
}

TEST_CASE("free functions log through the default logger", "[core][log]") {
    auto& logger = ws::log::default_logger();
    const auto channel = ws::log::channel("free-functions");
    logger.set_level(channel, Level::Debug);
    ws::log::debug(channel, "value {} and {}", 42, std::string("text"));
    ws::log::trace(channel, "filtered {}", 1);
    logger.flush();

    const auto recent = logger.recent();
    REQUIRE_FALSE(recent.empty());
    CHECK(recent.back().text == "value 42 and text");
    CHECK(recent.back().channel_name == "free-functions");
    CHECK(std::string_view(recent.back().where.file_name()).ends_with("log_tests.cpp"));
}

TEST_CASE("removed sinks receive what was submitted before, nothing after", "[core][log]") {
    Logger logger;
    auto sink = std::make_shared<CaptureSink>();
    logger.add_sink(sink);
    logger.submit(Level::Info, ws::log::general, std::source_location::current(), "before");
    logger.remove_sink(sink);
    logger.submit(Level::Info, ws::log::general, std::source_location::current(), "after");
    logger.flush();
    REQUIRE(sink->records.size() == 1);
    CHECK(sink->records.front().text == "before");
}
