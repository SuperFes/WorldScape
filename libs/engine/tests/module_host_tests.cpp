#include <ws/engine/module_host.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <memory>
#include <string>
#include <vector>

namespace {

using ws::engine::Module;
using ws::engine::ModuleCatalog;
using ws::engine::ModuleContext;
using ws::engine::ModuleHost;
using ws::engine::ModuleInfo;

// Shared record of what modules did, in order.
struct Journal {
    std::vector<std::string> events;
};

class TestModule : public Module {
public:
    TestModule(std::string name, Journal& journal, bool fail)
        : name_(std::move(name)), journal_(journal), fail_(fail) {}

    ws::Status start(ModuleContext& context) override {
        journal_.events.push_back("start " + name_);
        if (auto value = context.config().get_or<std::int64_t>("value", 0)) {
            value_ = *value;
        }
        if (fail_) {
            return ws::make_error(ws::ErrorCode::InitFailed, "refused");
        }
        return {};
    }
    void stop() noexcept override { journal_.events.push_back("stop " + name_); }
    void report(ws::report::Section& section) const override {
        section.add("value", std::to_string(value_));
    }

    [[nodiscard]] std::int64_t value() const { return value_; }

private:
    std::string name_;
    Journal& journal_;
    bool fail_;
    std::int64_t value_ = 0;
};

// Looks up its dependencies while starting.
class ConsumerModule : public Module {
public:
    explicit ConsumerModule(Journal& journal) : journal_(journal) {}

    ws::Status start(ModuleContext& context) override {
        auto base = context.dependency<TestModule>("base");
        if (!base) {
            return std::unexpected(base.error());
        }
        journal_.events.push_back(std::format("consumer sees base value {}", base->get().value()));
        journal_.events.push_back(std::format("consumer has extra: {}", context.has("extra")));
        auto undeclared = context.dependency<TestModule>("other");
        journal_.events.push_back(std::format("undeclared lookup ok: {}", undeclared.has_value()));
        return {};
    }

private:
    Journal& journal_;
};

// Keeps the paths it was started with.
class PathsModule : public Module {
public:
    explicit PathsModule(ws::engine::ModulePaths& seen) : seen_(seen) {}

    ws::Status start(ModuleContext& context) override {
        seen_ = context.paths();
        return {};
    }

private:
    ws::engine::ModulePaths& seen_;
};

ModuleInfo test_info(const std::string& name, Journal& journal,
                     std::vector<std::string> requires_modules,
                     std::vector<std::string> optional_modules = {}, bool fail = false) {
    return ModuleInfo{
        .name = name,
        .description = "test",
        .requires_modules = std::move(requires_modules),
        .optional_modules = std::move(optional_modules),
        .create = [name, &journal,
                   fail] { return std::make_unique<TestModule>(name, journal, fail); },
    };
}

struct Fixture {
    Fixture() {
        ws::log::Logger::Options options;
        options.async = false;
        logger = std::make_unique<ws::log::Logger>(options);
        reporter = std::make_unique<ws::report::Reporter>(*logger);
    }

    static ws::Config config(std::string_view text) {
        auto parsed = ws::Config::parse(text, "test.toml");
        REQUIRE(parsed);
        return *parsed;
    }

    Journal journal;
    ModuleCatalog catalog;
    std::unique_ptr<ws::log::Logger> logger;
    std::unique_ptr<ws::report::Reporter> reporter;
};

} // namespace

TEST_CASE("the catalog rejects duplicate and malformed modules", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("a", f.journal, {})));
    CHECK(f.catalog.add(test_info("a", f.journal, {})).error().code ==
          ws::ErrorCode::AlreadyExists);
    CHECK_FALSE(f.catalog.add(test_info("a.b", f.journal, {})));
    CHECK_FALSE(f.catalog.add(ModuleInfo{.name = "x",
                                         .description = "",
                                         .requires_modules = {},
                                         .optional_modules = {},
                                         .create = nullptr}));
    CHECK(f.catalog.names() == std::vector<std::string>{"a"});
}

TEST_CASE("resolve orders dependencies first and keeps request order", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("window", f.journal, {})));
    REQUIRE(f.catalog.add(test_info("render", f.journal, {"window"})));
    REQUIRE(f.catalog.add(test_info("world", f.journal, {})));
    REQUIRE(f.catalog.add(test_info("editor", f.journal, {"render", "world"})));
    const ModuleHost host(f.catalog, *f.logger, *f.reporter, {});

    const std::vector<std::string> requested{"world", "editor"};
    CHECK(host.resolve(requested) ==
          std::vector<std::string>{"world", "window", "render", "editor"});
}

TEST_CASE("resolve reports unknown modules and cycles", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("a", f.journal, {"b"})));
    REQUIRE(f.catalog.add(test_info("b", f.journal, {"c"})));
    REQUIRE(f.catalog.add(test_info("c", f.journal, {"a"})));
    REQUIRE(f.catalog.add(test_info("d", f.journal, {"missing"})));
    const ModuleHost host(f.catalog, *f.logger, *f.reporter, {});

    auto cycle = host.resolve(std::vector<std::string>{"a"});
    REQUIRE_FALSE(cycle);
    CHECK(cycle.error().code == ws::ErrorCode::DependencyCycle);
    CHECK(cycle.error().message.contains("a -> b -> c -> a"));

    auto unknown = host.resolve(std::vector<std::string>{"nope"});
    REQUIRE_FALSE(unknown);
    CHECK(unknown.error().message.contains("unknown module 'nope'"));

    auto missing = host.resolve(std::vector<std::string>{"d"});
    REQUIRE_FALSE(missing);
    CHECK(missing.error().message.contains("'d' requires 'missing'"));
}

TEST_CASE("optional dependencies order only enabled modules", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("profiler", f.journal, {})));
    REQUIRE(f.catalog.add(test_info("world", f.journal, {}, {"profiler"})));
    const ModuleHost host(f.catalog, *f.logger, *f.reporter, {});

    CHECK(host.resolve(std::vector<std::string>{"world"}) == std::vector<std::string>{"world"});
    CHECK(host.resolve(std::vector<std::string>{"world", "profiler"}) ==
          std::vector<std::string>{"profiler", "world"});
}

TEST_CASE("modules start in order with their config and stop in reverse", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("base", f.journal, {})));
    REQUIRE(f.catalog.add(test_info("top", f.journal, {"base"})));
    {
        ModuleHost host(f.catalog, *f.logger, *f.reporter, {});
        REQUIRE(host.start(Fixture::config(R"(
[engine]
modules = ["top"]
[modules.base]
value = 7
)")));
        CHECK(host.running() == std::vector<std::string>{"base", "top"});

        const std::string report = f.reporter->make("test").render();
        CHECK(report.contains("running : [\"base\", \"top\"]"));
        CHECK(report.contains("== module base ==\nvalue : 7"));
    }
    CHECK(f.journal.events ==
          std::vector<std::string>{"start base", "start top", "stop top", "stop base"});
    CHECK_FALSE(f.reporter->make("after").render().contains("== modules =="));
}

TEST_CASE("a failing module unwinds the ones already started", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("base", f.journal, {})));
    REQUIRE(f.catalog.add(test_info("broken", f.journal, {"base"}, {}, true)));
    ModuleHost host(f.catalog, *f.logger, *f.reporter, {});

    auto status = host.start(Fixture::config("engine.modules = [\"broken\"]\n"));
    REQUIRE_FALSE(status);
    CHECK(status.error().code == ws::ErrorCode::InitFailed);
    CHECK(status.error().message.contains("'broken' failed to start: refused"));
    CHECK(host.running().empty());
    CHECK(f.journal.events == std::vector<std::string>{"start base", "start broken", "stop base"});
}

TEST_CASE("modules reach only the dependencies they declared", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("base", f.journal, {})));
    REQUIRE(f.catalog.add(test_info("other", f.journal, {})));
    REQUIRE(f.catalog.add(test_info("extra", f.journal, {})));
    REQUIRE(f.catalog.add(ModuleInfo{
        .name = "consumer",
        .description = "test",
        .requires_modules = {"base"},
        .optional_modules = {"extra"},
        .create = [&f] { return std::make_unique<ConsumerModule>(f.journal); },
    }));
    ModuleHost host(f.catalog, *f.logger, *f.reporter, {});
    REQUIRE(host.start(Fixture::config(R"(
engine.modules = ["other", "consumer"]
modules.base.value = 3
)")));
    CHECK(std::ranges::contains(f.journal.events, "consumer sees base value 3"));
    CHECK(std::ranges::contains(f.journal.events, "consumer has extra: false"));
    CHECK(std::ranges::contains(f.journal.events, "undeclared lookup ok: false"));
}

TEST_CASE("settings for modules that are not enabled are warned about", "[engine][modules]") {
    Fixture f;
    REQUIRE(f.catalog.add(test_info("base", f.journal, {})));
    ModuleHost host(f.catalog, *f.logger, *f.reporter, {});
    REQUIRE(host.start(Fixture::config("engine.modules = [\"base\"]\nmodules.ghost.value = 1\n")));
    const auto recent = f.logger->recent();
    CHECK(std::ranges::any_of(recent, [](const ws::log::Record& r) {
        return r.level == ws::log::Level::Warn && r.text.contains("[modules.ghost]");
    }));
}

TEST_CASE("modules see the run's paths", "[engine][modules]") {
    Fixture f;
    ws::engine::ModulePaths seen;
    REQUIRE(f.catalog.add(
        ModuleInfo{.name = "paths",
                   .description = "test",
                   .requires_modules = {},
                   .optional_modules = {},
                   .create = [&seen] { return std::make_unique<PathsModule>(seen); }}));
    ModuleHost host(f.catalog, *f.logger, *f.reporter,
                    {.config_dir = "/etc/game", .var = "/srv/game/var"});
    REQUIRE(host.start(Fixture::config("[engine]\nmodules = [\"paths\"]\n")));
    CHECK(seen.config_dir == "/etc/game");
    CHECK(seen.var == "/srv/game/var");
    host.stop();
}
