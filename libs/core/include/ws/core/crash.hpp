#pragma once

#include <ws/core/log.hpp>
#include <ws/core/result.hpp>

#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace ws::crash {

// Keeps the most recent formatted log lines where a signal handler can read them without locks
// or allocation. Attach it to a logger to have those lines in a crash dump.
class CrashLogSink final : public log::Sink {
public:
    void write(const log::Record& record) override;
};

// Lines currently held, oldest first. For tests and diagnostics; not signal-safe.
[[nodiscard]] std::vector<std::string> held_lines();

// While alive, fatal signals (SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT) append a dump to
// <directory>/crash.log and stderr: signal, recent log lines and a backtrace. The process then
// dies with the original signal so core dumps and exit status are unchanged. std::terminate logs
// the active exception at Fatal before aborting into the same path.
//
// This is in-process and best effort: a corrupted heap can still defeat it. Only one guard may
// exist at a time.
class CrashGuard {
public:
    struct Options {
        std::filesystem::path directory;
    };

    static Result<std::unique_ptr<CrashGuard>> install(const Options& options);

    CrashGuard(const CrashGuard&) = delete;
    CrashGuard& operator=(const CrashGuard&) = delete;
    CrashGuard(CrashGuard&&) = delete;
    CrashGuard& operator=(CrashGuard&&) = delete;
    ~CrashGuard();

    [[nodiscard]] const std::filesystem::path& crash_file() const noexcept { return file_; }

    struct Saved;
    // Use install(); public only so make_unique can reach it.
    CrashGuard(std::filesystem::path file, std::unique_ptr<Saved> saved);

private:
    std::filesystem::path file_;
    std::unique_ptr<Saved> saved_;
};

} // namespace ws::crash
