#include <ws/core/config.hpp>

#include <ws/core/log_config.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr std::string_view sample = R"(
name = "test world"

[planet]
radius_m = 12500
gravity = 9.81
seed = 42
features = ["caves", "rivers"]

[planet.ocean]
enabled = true
)";

ws::Config sample_config() {
    auto config = ws::Config::parse(sample, "sample.toml");
    REQUIRE(config);
    return *config;
}

} // namespace

TEST_CASE("config reads typed values by dotted path", "[core][config]") {
    const auto config = sample_config();
    CHECK(config.get<std::string>("name") == "test world");
    CHECK(config.get<std::int64_t>("planet.radius_m") == 12500);
    CHECK(config.get<std::uint32_t>("planet.seed") == 42U);
    CHECK(config.get<double>("planet.gravity") == 9.81);
    CHECK(config.get<double>("planet.radius_m") == 12500.0);
    CHECK(config.get<bool>("planet.ocean.enabled") == true);
    CHECK(config.get<std::vector<std::string>>("planet.features") ==
          std::vector<std::string>{"caves", "rivers"});
}

TEST_CASE("config errors name the path and the source position", "[core][config]") {
    const auto config = sample_config();

    auto missing = config.get<double>("planet.mass");
    REQUIRE_FALSE(missing);
    CHECK(missing.error().code == ws::ErrorCode::NotFound);
    CHECK(missing.error().message.contains("planet.mass"));

    auto wrong = config.get<bool>("planet.radius_m");
    REQUIRE_FALSE(wrong);
    CHECK(wrong.error().code == ws::ErrorCode::InvalidArgument);
    CHECK(wrong.error().message.contains("sample.toml:5:"));
    CHECK(wrong.error().message.contains("is a integer, expected a boolean"));

    auto narrow = config.get<std::uint8_t>("planet.radius_m");
    REQUIRE_FALSE(narrow);
    CHECK(narrow.error().code == ws::ErrorCode::OutOfRange);
}

TEST_CASE("get_or only falls back when the key is absent", "[core][config]") {
    const auto config = sample_config();
    CHECK(config.get_or<double>("planet.mass", 1.0) == 1.0);
    CHECK(config.get_or<std::int64_t>("planet.seed", 7) == 42);
    CHECK_FALSE(config.get_or<std::string>("planet.seed", "x"));
}

TEST_CASE("sections keep the full path in messages", "[core][config]") {
    const auto config = sample_config();
    auto planet = config.section("planet");
    REQUIRE(planet);
    CHECK(planet->prefix() == "planet");
    CHECK(planet->get<bool>("ocean.enabled") == true);
    CHECK(planet->keys() ==
          std::vector<std::string>{"features", "gravity", "ocean", "radius_m", "seed"});

    auto missing = planet->get<int>("depth");
    REQUIRE_FALSE(missing);
    CHECK(missing.error().message.contains("'planet.depth'"));

    CHECK_FALSE(config.section("name"));
    CHECK_FALSE(config.section("nowhere"));
    auto empty = config.section_or_empty("nowhere");
    REQUIRE(empty);
    CHECK(empty->keys()->empty());
}

TEST_CASE("parse errors report line and column", "[core][config]") {
    auto bad = ws::Config::parse("a = = 1\n", "bad.toml");
    REQUIRE_FALSE(bad);
    CHECK(bad.error().code == ws::ErrorCode::Parse);
    CHECK(bad.error().message.starts_with("bad.toml:1:"));
    CHECK(ws::Config::load("/nonexistent/ws.toml").error().code == ws::ErrorCode::NotFound);
}

TEST_CASE("dump re-serialises the document", "[core][config]") {
    const auto config = sample_config();
    auto again = ws::Config::parse(config.dump());
    REQUIRE(again);
    CHECK(again->get<std::int64_t>("planet.radius_m") == 12500);
}

TEST_CASE("log config sets levels and rejects unknown settings", "[core][config][log]") {
    ws::log::Logger::Options options;
    options.async = false;
    ws::log::Logger logger(options);

    auto good = ws::Config::parse(R"(
level = "warn"
console = false
file = false
[channels]
world = "trace"
)");
    REQUIRE(good);
    REQUIRE(ws::log::apply_config(logger, *good, "."));
    CHECK(logger.level(ws::log::general) == ws::log::Level::Warn);
    CHECK(logger.level(logger.channel("world")) == ws::log::Level::Trace);

    auto typo = ws::Config::parse("levle = \"info\"\n");
    REQUIRE(typo);
    auto status = ws::log::apply_config(logger, *typo, ".");
    REQUIRE_FALSE(status);
    CHECK(status.error().message.contains("levle"));

    auto bad_level = ws::Config::parse("level = \"loud\"\nfile = false\nconsole = false\n");
    REQUIRE(bad_level);
    CHECK_FALSE(ws::log::apply_config(logger, *bad_level, "."));
}

TEST_CASE("a rejected log config changes nothing", "[core][config][log]") {
    ws::log::Logger::Options options;
    options.async = false;
    ws::log::Logger logger(options);

    auto bad = ws::Config::parse(R"(
level = "error"
console = false
file = "yes"
)");
    REQUIRE(bad);
    CHECK_FALSE(ws::log::apply_config(logger, *bad, "."));
    CHECK(logger.level(ws::log::general) == ws::log::Level::Info);
}

TEST_CASE("config tables report settings nobody reads", "[core][config]") {
    const auto config = ws::Config::parse("[world]\nradius_m = 1\nraduis_m = 2\n", "t.toml");
    REQUIRE(config);
    const auto world = config->section("world");
    REQUIRE(world);
    constexpr std::array<std::string_view, 2> known{"radius_m", "raduis_m"};
    CHECK(world->check_keys(known));
    constexpr std::array<std::string_view, 1> strict{"radius_m"};
    const auto refused = world->check_keys(strict);
    REQUIRE_FALSE(refused);
    CHECK(refused.error().code == ws::ErrorCode::InvalidArgument);
    CHECK(refused.error().message == "t.toml: unknown setting 'world.raduis_m'");
}
