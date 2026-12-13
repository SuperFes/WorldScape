#include <ws/core/assert.hpp>

#include <catch2/catch_test_macros.hpp>

#include <string>

namespace {

struct AssertionThrown {
    std::string expression;
    std::string message;
};

[[noreturn]] void throwing_handler(const ws::AssertionInfo& info) {
    throw AssertionThrown{.expression = std::string(info.expression),
                          .message = std::string(info.message)};
}

class HandlerGuard {
public:
    HandlerGuard() : previous_(ws::set_assertion_handler(&throwing_handler)) {}
    HandlerGuard(const HandlerGuard&) = delete;
    HandlerGuard& operator=(const HandlerGuard&) = delete;
    HandlerGuard(HandlerGuard&&) = delete;
    HandlerGuard& operator=(HandlerGuard&&) = delete;
    ~HandlerGuard() { ws::set_assertion_handler(previous_); }

private:
    ws::AssertionHandler previous_;
};

} // namespace

TEST_CASE("WS_ASSERT reaches the handler only on failure", "[core][assert]") {
    const HandlerGuard guard;
    const int value = 3;
    CHECK_NOTHROW([&] { WS_ASSERT(value == 3, "holds"); }());
    try {
        WS_ASSERT(value == 4, "value must be four");
        FAIL("assertion did not fire");
    } catch (const AssertionThrown& thrown) {
        CHECK(thrown.expression == "value == 4");
        CHECK(thrown.message == "value must be four");
    }
}
