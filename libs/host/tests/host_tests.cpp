#include <ws/host/host.hpp>

#include <ws/core/config.hpp>
#include <ws/world_module/world_module.hpp>

#include <catch2/catch_test_macros.hpp>

#include <filesystem>
#include <format>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {

class TempDir {
public:
    TempDir() {
        std::random_device device;
        path_ = std::filesystem::temp_directory_path() /
                std::format("ws-host-test-{:08x}{:08x}", device(), device());
        std::filesystem::create_directories(path_);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    TempDir(TempDir&&) = delete;
    TempDir& operator=(TempDir&&) = delete;
    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path_, ec);
    }
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

    [[nodiscard]] std::filesystem::path write(const std::string& name,
                                              std::string_view text) const {
        const auto file = path_ / name;
        std::ofstream(file) << text;
        return file;
    }

private:
    std::filesystem::path path_;
};

class StubModule final : public ws::engine::Module {
public:
    explicit StubModule(bool fail) : fail_(fail) {}
    ws::Status start(ws::engine::ModuleContext& /*context*/) override {
        if (fail_) {
            return ws::make_error(ws::ErrorCode::InitFailed, "stub refused");
        }
        return {};
    }

private:
    bool fail_;
};

ws::engine::ModuleCatalog stub_catalog() {
    ws::engine::ModuleCatalog catalog;
    for (const bool fail : {false, true}) {
        REQUIRE(catalog.add({
            .name = fail ? "broken" : "stub",
            .description = "test module",
            .requires_modules = {},
            .optional_modules = {},
            .create = [fail] { return std::make_unique<StubModule>(fail); },
        }));
    }
    return catalog;
}

std::vector<std::filesystem::path> files_in(const std::filesystem::path& dir) {
    std::vector<std::filesystem::path> out;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        out.push_back(entry.path());
    }
    return out;
}

constexpr std::string_view quiet_config = R"(
[paths]
var = "var"
[log]
console = false
[engine]
modules = ["{}"]
)";

} // namespace

TEST_CASE("arguments parse into options", "[host]") {
    using Args = std::vector<std::string>;
    auto options = ws::host::parse_args(Args{"--config", "a.toml", "--report"});
    REQUIRE(options);
    CHECK(options->config == "a.toml");
    CHECK(options->report);
    CHECK_FALSE(options->list_modules);

    CHECK_FALSE(ws::host::parse_args(Args{"--config"}));
    CHECK_FALSE(ws::host::parse_args(Args{"--frobnicate"}));
    CHECK(ws::host::parse_args(Args{"-h"})->help);
}

TEST_CASE("a missing config file fails with exit code 2", "[host]") {
    const TempDir dir;
    const ws::host::Options options{.config = dir.path() / "absent.toml"};
    CHECK(ws::host::run(options, ws::log::default_logger(), stub_catalog()) == 2);
}

TEST_CASE("a clean run logs to var and writes a report on request", "[host]") {
    const TempDir dir;
    const auto config = dir.write("engine.toml", std::format(quiet_config, "stub"));
    const ws::host::Options options{.config = config, .report = true};
    REQUIRE(ws::host::run(options, ws::log::default_logger(), stub_catalog()) == 0);

    std::ifstream log(dir.path() / "var" / "log" / "worldscape.log");
    const std::string text{std::istreambuf_iterator<char>(log), std::istreambuf_iterator<char>()};
    CHECK(text.contains("started 'stub'"));
    CHECK(text.contains("WorldScape stopped with exit code 0"));

    const auto reports = files_in(dir.path() / "var" / "reports");
    REQUIRE(reports.size() == 1);
    CHECK(reports.front().filename().string().ends_with("-exit.txt"));
}

TEST_CASE("a module that fails to start gives exit code 1 and a report", "[host]") {
    const TempDir dir;
    const auto config = dir.write("engine.toml", std::format(quiet_config, "broken"));
    const ws::host::Options options{.config = config};
    REQUIRE(ws::host::run(options, ws::log::default_logger(), stub_catalog()) == 1);

    const auto reports = files_in(dir.path() / "var" / "reports");
    REQUIRE(reports.size() == 1);
    std::ifstream in(reports.front());
    const std::string text{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    CHECK(text.contains("reason : startup-failure"));
    CHECK(text.contains("stub refused"));
    CHECK(text.contains("== config =="));
}

TEST_CASE("invalid log settings stop the run before modules start", "[host]") {
    const TempDir dir;
    const auto config = dir.write("engine.toml", "[log]\nlevel = \"loud\"\n");
    const ws::host::Options options{.config = config};
    CHECK(ws::host::run(options, ws::log::default_logger(), stub_catalog()) == 2);
}

TEST_CASE("the shipped config is valid", "[host]") {
    auto config = ws::Config::load(std::filesystem::path(WS_SOURCE_DIR) / "config/worldscape.toml");
    REQUIRE(config);
    CHECK(config->get<std::vector<std::string>>("engine.modules"));
    const auto world = config->section("modules.world");
    REQUIRE(world);
    CHECK(ws::world_module::read_world_config(*world, {.config_dir = "", .var = "var"}));
    ws::engine::ModuleCatalog catalog;
    REQUIRE(ws::host::register_builtin_modules(catalog));
    CHECK(catalog.find("world") != nullptr);
}
