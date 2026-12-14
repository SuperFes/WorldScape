#include <ws/core/assert.hpp>

#include <ws/core/log.hpp>

#include <atomic>
#include <cstdlib>
#include <format>

namespace ws {

namespace {

void default_handler(const AssertionInfo& info) {
    log::default_logger().submit(
        log::Level::Fatal, log::general, info.where,
        std::format("assertion failed: {} ({})", info.expression, info.message));
}

// Process-wide by nature: assertions fire from any library without a context to carry it.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
constinit std::atomic<AssertionHandler> handler{&default_handler};

} // namespace

AssertionHandler set_assertion_handler(AssertionHandler next) noexcept {
    return handler.exchange(next != nullptr ? next : &default_handler);
}

void assertion_failed(const AssertionInfo& info) {
    handler.load()(info);
    std::abort();
}

} // namespace ws
