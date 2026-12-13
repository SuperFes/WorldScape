#include <ws/core/crash.hpp>

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <format>
#include <fstream>
#include <memory>
#include <random>
#include <string>

#if defined(__unix__) || defined(__APPLE__)
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

#include <csignal>
#endif

namespace {

ws::log::Logger::Options sync_options() {
    ws::log::Logger::Options options;
    options.async = false;
    options.default_level = ws::log::Level::Trace;
    return options;
}

} // namespace

TEST_CASE("the crash sink holds the most recent formatted lines", "[core][crash]") {
    ws::log::Logger logger(sync_options());
    logger.add_sink(std::make_shared<ws::crash::CrashLogSink>());
    for (int i = 0; i < 200; ++i) {
        logger.submit(ws::log::Level::Info, ws::log::general, std::source_location::current(),
                      std::format("line {}", i));
    }
    const auto lines = ws::crash::held_lines();
    REQUIRE(lines.size() == 128);
    CHECK(lines.front().contains("line 72 @ crash_tests.cpp:"));
    CHECK(lines.back().contains("line 199 @ crash_tests.cpp:"));
}

TEST_CASE("long lines are truncated, not overrun", "[core][crash]") {
    ws::log::Logger logger(sync_options());
    logger.add_sink(std::make_shared<ws::crash::CrashLogSink>());
    logger.submit(ws::log::Level::Info, ws::log::general, std::source_location::current(),
                  std::string(4000, 'x'));
    CHECK(ws::crash::held_lines().back().size() == 512);
}

#if defined(__unix__) || defined(__APPLE__)

TEST_CASE("a fatal signal writes a dump and still kills the process", "[core][crash]") {
    std::random_device device;
    const auto dir =
        std::filesystem::temp_directory_path() / std::format("ws-crash-test-{:08x}", device());

    const pid_t child = ::fork();
    REQUIRE(child >= 0);
    if (child == 0) {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): POSIX open's mode argument
        const int null_fd = ::open("/dev/null", O_WRONLY);
        if (null_fd >= 0) {
            ::dup2(null_fd, STDERR_FILENO);
        }
        auto guard = ws::crash::CrashGuard::install({.directory = dir});
        if (!guard) {
            ::_exit(3);
        }
        ws::log::Logger logger(sync_options());
        logger.add_sink(std::make_shared<ws::crash::CrashLogSink>());
        logger.submit(ws::log::Level::Info, ws::log::general, std::source_location::current(),
                      "marker before the crash");
        static_cast<void>(std::raise(SIGSEGV));
        ::_exit(4);
    }

    int status = 0;
    REQUIRE(::waitpid(child, &status, 0) == child);
    CHECK(WIFSIGNALED(status));
    CHECK(WTERMSIG(status) == SIGSEGV);

    std::ifstream in(dir / "crash.log");
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    CHECK(text.contains("WorldScape crash: SIGSEGV"));
    CHECK(text.contains("marker before the crash"));
    CHECK(text.contains("===== end of crash ====="));

    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

TEST_CASE("only one crash guard may be installed", "[core][crash]") {
    std::random_device device;
    const auto dir =
        std::filesystem::temp_directory_path() / std::format("ws-crash-test-{:08x}", device());
    {
        auto first = ws::crash::CrashGuard::install({.directory = dir});
        REQUIRE(first);
        auto second = ws::crash::CrashGuard::install({.directory = dir});
        REQUIRE_FALSE(second);
        CHECK(second.error().code == ws::ErrorCode::AlreadyExists);
    }
    CHECK(ws::crash::CrashGuard::install({.directory = dir}));
    std::error_code ec;
    std::filesystem::remove_all(dir, ec);
}

#endif
