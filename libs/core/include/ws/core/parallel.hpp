#pragma once

#include <ws/core/log.hpp>
#include <ws/core/result.hpp>

#include <algorithm>
#include <atomic>
#include <concepts>
#include <cstddef>
#include <format>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

namespace ws {

// The threads to use for `requested`: one per hardware thread when it is zero.
[[nodiscard]] unsigned resolve_threads(unsigned requested) noexcept;

// Runs `body(i)` for every i below `count` on up to `threads` threads (zero: one per hardware
// thread), the caller's among them, naming the others "<name> <n>" in the log. Indices start in
// order and once a call fails no further one starts, so every index below a failure still runs:
// the failure returned is that of the lowest failing index, however the threads interleave.
// The body is shared by every thread: whatever it changes must be safe to change concurrently.
template <typename Body>
    requires std::invocable<Body&, std::size_t> &&
             std::same_as<std::invoke_result_t<Body&, std::size_t>, Status>
Status parallel_for(std::size_t count, unsigned threads, std::string_view name, Body body) {
    std::atomic<std::size_t> next{0};
    std::atomic<bool> failed{false};
    std::mutex failure_mutex;
    std::optional<std::size_t> failed_at;
    std::optional<Error> failure;

    const auto work = [&] {
        while (!failed.load(std::memory_order_relaxed)) {
            const std::size_t i = next.fetch_add(1, std::memory_order_relaxed);
            if (i >= count) {
                return;
            }
            if (Status done = body(i); !done) {
                const std::scoped_lock lock{failure_mutex};
                if (!failed_at || i < *failed_at) {
                    failed_at = i;
                    failure = std::move(done.error());
                }
                failed.store(true, std::memory_order_relaxed);
            }
        }
    };

    const auto helpers =
        static_cast<std::size_t>(std::min<std::size_t>(resolve_threads(threads), count)) -
        (count == 0 ? 0 : 1);
    {
        std::vector<std::jthread> workers;
        workers.reserve(helpers);
        for (std::size_t t = 0; t < helpers; ++t) {
            workers.emplace_back([&, t] {
                log::set_thread_name(std::format("{} {}", name, t + 1));
                work();
            });
        }
        work();
    }
    if (failure) {
        return std::unexpected{std::move(*failure)};
    }
    return {};
}

} // namespace ws
