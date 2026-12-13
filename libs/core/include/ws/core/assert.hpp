#pragma once

#include <source_location>
#include <string_view>

namespace ws {

struct AssertionInfo {
    std::string_view expression;
    std::string_view message;
    std::source_location where;
};

// Called on a failed WS_ASSERT. The default logs at Fatal, flushes every sink and aborts. A
// handler that returns still ends in abort; tests install one that throws.
using AssertionHandler = void (*)(const AssertionInfo&);
AssertionHandler set_assertion_handler(AssertionHandler next) noexcept;

[[noreturn]] void assertion_failed(const AssertionInfo& info);

} // namespace ws

// Always on, in every build: invariants whose failure would otherwise corrupt memory or state.
#define WS_ASSERT(condition, message)                                                              \
    do {                                                                                           \
        if (!(condition)) [[unlikely]] {                                                           \
            ::ws::assertion_failed(                                                                \
                ::ws::AssertionInfo{#condition, message, std::source_location::current()});        \
        }                                                                                          \
    } while (false)
