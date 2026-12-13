#include <ws/core/result.hpp>

#include <catch2/catch_test_macros.hpp>

#include <string>

namespace {

ws::Result<int> parse_positive(int value) {
    if (value <= 0) {
        return ws::make_error(ws::ErrorCode::InvalidArgument, "must be positive");
    }
    return value;
}

} // namespace

TEST_CASE("Result carries values and errors", "[core][result]") {
    auto ok = parse_positive(3);
    REQUIRE(ok);
    CHECK(*ok == 3);

    auto bad = parse_positive(-1);
    REQUIRE_FALSE(bad);
    CHECK(bad.error().code == ws::ErrorCode::InvalidArgument);
    CHECK(bad.error().message == "must be positive");
}

TEST_CASE("Error::describe names the code, message and origin", "[core][result]") {
    auto bad = parse_positive(0);
    REQUIRE_FALSE(bad);
    const std::string text = bad.error().describe();
    CHECK(text.starts_with("invalid argument: must be positive ("));
    CHECK(text.contains("result_tests.cpp:"));
}
