#pragma once

#include <ws/core/assert.hpp>

#include <stdexcept>
#include <string>

namespace ws::testing {

// Thrown in place of aborting while a ThrowingAssertions guard is alive, so tests can check that
// a precondition is enforced: CHECK_THROWS_AS(call(), AssertionFailure).
class AssertionFailure : public std::logic_error {
public:
    using std::logic_error::logic_error;
};

class ThrowingAssertions {
public:
    ThrowingAssertions() : previous_(set_assertion_handler(&raise)) {}
    ThrowingAssertions(const ThrowingAssertions&) = delete;
    ThrowingAssertions& operator=(const ThrowingAssertions&) = delete;
    ThrowingAssertions(ThrowingAssertions&&) = delete;
    ThrowingAssertions& operator=(ThrowingAssertions&&) = delete;
    ~ThrowingAssertions() { set_assertion_handler(previous_); }

private:
    [[noreturn]] static void raise(const AssertionInfo& info) {
        throw AssertionFailure(std::string(info.message));
    }

    AssertionHandler previous_;
};

} // namespace ws::testing
