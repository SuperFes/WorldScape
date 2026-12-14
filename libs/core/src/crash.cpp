#include <ws/core/crash.hpp>

#include <ws/core/unsafe.hpp>

#include <array>
#include <atomic>
#include <charconv>
#include <cstdint>
#include <exception>
#include <format>
#include <string_view>

#if defined(__unix__) || defined(__APPLE__)
// NOLINTNEXTLINE(cppcoreguidelines-macro-usage): selects platform code at preprocessing
#define WS_CRASH_POSIX 1
#include <fcntl.h>
#include <signal.h> // NOLINT(modernize-deprecated-headers): sigaction, sigaltstack are POSIX
#include <unistd.h>

#include <csignal>
#if __has_include(<execinfo.h>)
// NOLINTNEXTLINE(cppcoreguidelines-macro-usage): selects platform code at preprocessing
#define WS_CRASH_BACKTRACE 1
#include <execinfo.h>
#endif
#endif

namespace ws::crash {

namespace {

// Lock-free storage the signal handler can read. One writer (the logger's delivery, which is
// serialised), any number of readers; a line being overwritten during a crash may come out torn.
constexpr std::size_t slot_count = 128;
constexpr std::size_t slot_size = 512;

struct Slot {
    std::atomic<std::uint32_t> length{0};
    std::array<std::atomic<char>, slot_size> text{};
};

struct Ring {
    std::atomic<std::uint64_t> written{0};
    std::array<Slot, slot_count> slots{};
};

static_assert(std::atomic<char>::is_always_lock_free);
static_assert(std::atomic<std::uint32_t>::is_always_lock_free);
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);

// Signal handlers have no context argument, so the ring and crash path are process-wide.
Ring& ring() {
    static Ring instance;
    return instance;
}

template <typename Emit>
void for_each_held(const Emit& emit) {
    auto& r = ring();
    const std::uint64_t written = r.written.load(std::memory_order_acquire);
    const std::uint64_t first = written > slot_count ? written - slot_count : 0;
    std::array<char, slot_size> line{};
    for (std::uint64_t n = first; n < written; ++n) {
        const Slot& slot = r.slots.at(static_cast<std::size_t>(n % slot_count));
        const std::size_t length =
            std::min<std::size_t>(slot.length.load(std::memory_order_acquire), slot_size);
        for (std::size_t i = 0; i < length; ++i) {
            line.at(i) = slot.text.at(i).load(std::memory_order_relaxed);
        }
        emit(std::string_view(line.data(), length));
    }
}

#if defined(WS_CRASH_POSIX)

constexpr std::size_t path_capacity = 4096;
constexpr std::size_t alt_stack_size = std::size_t{64} * 1024;
constexpr std::array fatal_signals{SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT};

struct HandlerState {
    std::array<char, path_capacity> path{};
    std::atomic<bool> installed{false};
};

HandlerState& state() {
    static HandlerState instance;
    return instance;
}

void write_all(int fd, std::string_view text) {
    while (!text.empty()) {
        const ssize_t n = ::write(fd, text.data(), text.size());
        if (n <= 0) {
            return;
        }
        text.remove_prefix(static_cast<std::size_t>(n));
    }
}

std::string_view signal_name(int sig) {
    switch (sig) {
    case SIGSEGV:
        return "SIGSEGV (invalid memory access)";
    case SIGBUS:
        return "SIGBUS (bus error)";
    case SIGFPE:
        return "SIGFPE (arithmetic error)";
    case SIGILL:
        return "SIGILL (illegal instruction)";
    case SIGABRT:
        return "SIGABRT (abort)";
    default:
        return "unknown signal";
    }
}

void write_number(int fd, std::uint64_t value) {
    std::array<char, 24> digits{};
    WS_UNSAFE_BUFFER_BEGIN
    const auto [end, ec] = std::to_chars(digits.data(), digits.data() + digits.size(), value);
    const auto length = static_cast<std::size_t>(end - digits.data());
    WS_UNSAFE_BUFFER_END
    if (ec == std::errc{}) {
        write_all(fd, std::string_view(digits.data(), length));
    }
}

void dump(int fd, int sig) {
    write_all(fd, "\n===== WorldScape crash: ");
    write_all(fd, signal_name(sig));
    write_all(fd, " in pid ");
    write_number(fd, static_cast<std::uint64_t>(::getpid()));
    write_all(fd, " =====\n-- recent log --\n");
    for_each_held([fd](std::string_view line) {
        write_all(fd, line);
        write_all(fd, "\n");
    });
#if defined(WS_CRASH_BACKTRACE)
    write_all(fd, "-- backtrace --\n");
    std::array<void*, 64> frames{};
    const int count = ::backtrace(frames.data(), static_cast<int>(frames.size()));
    ::backtrace_symbols_fd(frames.data(), count, fd);
#endif
    write_all(fd, "===== end of crash =====\n");
}

extern "C" void on_fatal_signal(int sig) {
    if (state().installed.load(std::memory_order_acquire)) {
        // NOLINTNEXTLINE(cppcoreguidelines-pro-type-vararg): POSIX open's mode argument
        const int fd = ::open(state().path.data(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
        if (fd >= 0) {
            dump(fd, sig);
            ::close(fd);
        }
        dump(STDERR_FILENO, sig);
    }
    // SA_RESETHAND restored the default action; die the way we would have without us.
    static_cast<void>(::raise(sig));
}

#endif

// Restored when the guard goes away.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
std::terminate_handler previous_terminate = nullptr;

[[noreturn]] void on_terminate() {
    std::string what = "no active exception";
    if (const auto current = std::current_exception()) {
        try {
            std::rethrow_exception(current);
        } catch (const std::exception& e) {
            what = std::format("uncaught exception: {}", e.what());
        } catch (...) {
            what = "uncaught exception of unknown type";
        }
    }
    auto& logger = log::default_logger();
    logger.submit(log::Level::Fatal, log::general, std::source_location::current(),
                  std::format("std::terminate: {}", what));
    std::abort();
}

} // namespace

void CrashLogSink::write(const log::Record& record) {
    const std::string line = log::format_record(record, true);
    auto& r = ring();
    const std::uint64_t n = r.written.load(std::memory_order_relaxed);
    Slot& slot = r.slots.at(static_cast<std::size_t>(n % slot_count));
    const std::size_t length = std::min(line.size(), slot_size);
    slot.length.store(0, std::memory_order_relaxed);
    for (std::size_t i = 0; i < length; ++i) {
        slot.text.at(i).store(line.at(i), std::memory_order_relaxed);
    }
    slot.length.store(static_cast<std::uint32_t>(length), std::memory_order_release);
    r.written.store(n + 1, std::memory_order_release);
}

std::vector<std::string> held_lines() {
    std::vector<std::string> out;
    for_each_held([&](std::string_view line) { out.emplace_back(line); });
    return out;
}

#if defined(WS_CRASH_POSIX)

struct CrashGuard::Saved {
    std::array<struct sigaction, fatal_signals.size()> actions{};
    std::vector<std::byte> alt_stack;
    stack_t previous_stack{};
};

Result<std::unique_ptr<CrashGuard>> CrashGuard::install(const Options& options) {
    auto& s = state();
    if (s.installed.load(std::memory_order_acquire)) {
        return make_error(ErrorCode::AlreadyExists, "a crash guard is already installed");
    }
    std::error_code ec;
    std::filesystem::create_directories(options.directory, ec);
    if (ec) {
        return make_error(ErrorCode::Io, std::format("cannot create crash directory '{}': {}",
                                                     options.directory.string(), ec.message()));
    }
    auto file = std::filesystem::absolute(options.directory / "crash.log", ec);
    const std::string native = file.string();
    if (ec || native.size() + 1 > path_capacity) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("crash file path '{}' is unusable", native));
    }
    s.path.fill('\0');
    std::ranges::copy(native, s.path.begin());

#if defined(WS_CRASH_BACKTRACE)
    // The first backtrace() call may load libgcc and allocate; do it now rather than mid-crash.
    std::array<void*, 4> warm{};
    static_cast<void>(::backtrace(warm.data(), static_cast<int>(warm.size())));
#endif

    auto saved = std::make_unique<Saved>();
    saved->alt_stack.resize(alt_stack_size);
    // An alternate stack lets the handler run after a stack overflow.
    stack_t stack{};
    stack.ss_sp = saved->alt_stack.data();
    stack.ss_size = saved->alt_stack.size();
    if (::sigaltstack(&stack, &saved->previous_stack) != 0) {
        return make_error(ErrorCode::InitFailed, "sigaltstack failed");
    }

    struct sigaction action{};
    action.sa_handler = &on_fatal_signal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = static_cast<int>(SA_RESETHAND | SA_ONSTACK);
    for (std::size_t i = 0; i < fatal_signals.size(); ++i) {
        ::sigaction(fatal_signals.at(i), &action, &saved->actions.at(i));
    }
    previous_terminate = std::set_terminate(&on_terminate);
    s.installed.store(true, std::memory_order_release);
    return std::make_unique<CrashGuard>(std::move(file), std::move(saved));
}

CrashGuard::~CrashGuard() {
    state().installed.store(false, std::memory_order_release);
    std::set_terminate(previous_terminate);
    for (std::size_t i = 0; i < fatal_signals.size(); ++i) {
        ::sigaction(fatal_signals.at(i), &saved_->actions.at(i), nullptr);
    }
    ::sigaltstack(&saved_->previous_stack, nullptr);
}

#else

struct CrashGuard::Saved {};

Result<std::unique_ptr<CrashGuard>> CrashGuard::install(const Options& /*options*/) {
    return make_error(ErrorCode::Unsupported, "crash handling is not implemented on this platform");
}

CrashGuard::~CrashGuard() = default;

#endif

CrashGuard::CrashGuard(std::filesystem::path file, std::unique_ptr<Saved> saved)
    : file_(std::move(file)), saved_(std::move(saved)) {}

} // namespace ws::crash
