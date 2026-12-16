#include <ws/world_module/world_module.hpp>

#include <ws/engine/module_host.hpp>
#include <ws/testing/temp_dir.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

using namespace ws::world_module;
using ws::testing::unwrap;

namespace {

ws::Config parse(const std::string& text) {
    return unwrap(ws::Config::parse(text, "world.toml"));
}

ws::Config world_section(const std::string& text) {
    return unwrap(parse("[modules.world]\n" + text).section("modules.world"));
}

ws::engine::ModulePaths paths() {
    return {.config_dir = "/etc/ws", .var = "/srv/ws/var"};
}

// A planet small enough to generate and map in a test.
constexpr const char* small_planet = "seed = 11\n"
                                     "radius_m = 1000\n"
                                     "headroom_m = 200\n"
                                     "relief_m = 80\n"
                                     "map_width = 32\n"
                                     "[modules.world.tectonics]\n"
                                     "cells = 642\n"
                                     "plates = 5\n"
                                     "duration_myr = 40\n"
                                     "[modules.world.climate]\n"
                                     "cells = 642\n";

struct Host {
    Host() {
        ws::log::Logger::Options options;
        options.async = false;
        logger = std::make_unique<ws::log::Logger>(options);
        reporter = std::make_unique<ws::report::Reporter>(*logger);
        REQUIRE(catalog.add(world_module_info()));
    }

    std::unique_ptr<ws::log::Logger> logger;
    std::unique_ptr<ws::report::Reporter> reporter;
    ws::engine::ModuleCatalog catalog;
};

std::string config_text(const std::string& world) {
    return "[engine]\nmodules = [\"world\"]\n[modules.world]\n" + world;
}

} // namespace

TEST_CASE("world config fills defaults and places files in var", "[world_module]") {
    const WorldConfig c = unwrap(read_world_config(world_section("seed = 4\n"), paths()));
    CHECK(c.seed == 4);
    CHECK(c.file == std::filesystem::path{"/srv/ws/var/world/planet.wsterrain"});
    CHECK(c.extent.radius_m == 12'500.0);
    CHECK(c.extent.headroom_m == 3'000.0);
    CHECK(c.extent.leaf_size_m == 0.25);
    CHECK(c.generation.radius_m == 12'500.0);
    CHECK(c.generation.relief_m == 1'000.0);
    CHECK(c.generation.sea_level_m == 0.0);
    CHECK(c.map_width == 1024);
    CHECK(c.threads == 0);
    CHECK(c.generation.tectonics == ws::tectonics::Settings{});
    CHECK(c.generation.soil_depth_m == 2.0);
    CHECK(c.generation.climate == ws::climate::Settings{});

    const WorldConfig absolute =
        unwrap(read_world_config(world_section("seed = 4\nfile = \"/data/p.db\"\n"), paths()));
    CHECK(absolute.file == std::filesystem::path{"/data/p.db"});
}

TEST_CASE("world config refuses what no planet can have", "[world_module]") {
    const auto refused = [](const std::string& text) {
        const auto result = read_world_config(world_section(text), paths());
        REQUIRE_FALSE(result);
        return result.error().code;
    };
    CHECK(refused("") == ws::ErrorCode::NotFound);
    CHECK(refused("seed = 1\nraduis_m = 5\n") == ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = -1\n") == ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = \"one\"\n") != ws::ErrorCode::Unknown);
    CHECK(refused("seed = 1\nmap_width = 33\n") == ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\nrelief_m = 20000\n") == ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\nsea_level_m = 5000\n") == ws::ErrorCode::InvalidArgument);
    CHECK(read_world_config(world_section("seed = 1\nmap_width = 0\n"), paths()));
    CHECK(refused("seed = 1\nthreads = -1\n") == ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\nthreads = 1025\n") == ws::ErrorCode::InvalidArgument);
    CHECK(unwrap(read_world_config(world_section("seed = 1\nthreads = 3\n"), paths())).threads ==
          3);
    CHECK(refused("seed = 1\n[modules.world.tectonics]\nplats = 5\n") ==
          ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\n[modules.world.tectonics]\nplates = 1\n") ==
          ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\n[modules.world.tectonics]\ncells = -5\n") ==
          ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\nsoil_depth_m = -1\n") == ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\n[modules.world.climate]\ntilt = 5\n") ==
          ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\n[modules.world.climate]\naxial_tilt_deg = 100\n") ==
          ws::ErrorCode::InvalidArgument);
    CHECK(refused("seed = 1\n[modules.world.climate]\nretrograde = 1\n") != ws::ErrorCode::Unknown);
}

TEST_CASE("world config reads the climate table", "[world_module]") {
    const WorldConfig c = unwrap(read_world_config(
        world_section("seed = 4\nsoil_depth_m = 3.5\n[modules.world.climate]\ncells = 2562\n"
                      "axial_tilt_deg = 10\nrotation_period_h = 12\nretrograde = true\n"
                      "temperature_offset_c = -4\n"),
        paths()));
    const ws::climate::Settings& k = c.generation.climate;
    CHECK(c.generation.soil_depth_m == 3.5);
    CHECK(k.cells == 2562);
    CHECK(k.axial_tilt_deg == 10.0);
    CHECK(k.rotation_period_h == 12.0);
    CHECK(k.retrograde);
    CHECK(k.temperature_offset_c == -4.0);
}

TEST_CASE("world config reads the surface and export tables", "[world_module]") {
    const WorldConfig c = unwrap(read_world_config(
        world_section("seed = 4\n[modules.world.surface]\nedge_m = 0.25\npatch_size_m = 16\n"
                      "[modules.world.export]\nlatitude_deg = 12.5\nlongitude_deg = -40\n"
                      "extent_m = 48\nfile = \"out/here.ply\"\n"),
        paths()));
    CHECK(c.surface.edge_m == 0.25);
    CHECK(c.surface.patch_size_m == 16.0);
    CHECK(c.ground_export.latitude_deg == 12.5);
    CHECK(c.ground_export.longitude_deg == -40.0);
    CHECK(c.ground_export.extent_m == 48.0);
    CHECK(c.ground_export.file == "/srv/ws/var/out/here.ply");

    const WorldConfig plain = unwrap(read_world_config(world_section("seed = 4\n"), paths()));
    CHECK(plain.ground_export.extent_m == 0.0);
    CHECK(plain.surface.patch_size_m == 32.0);

    for (const char* bad :
         {"[modules.world.surface]\nedge_m = 0\n",
          "[modules.world.surface]\nedge_m = 4\npatch_size_m = 8\n",
          "[modules.world.export]\nlatitude_deg = 91\n",
          "[modules.world.export]\nlongitude_deg = -181\n",
          "[modules.world.export]\nextent_m = -1\n", "[modules.world.export]\nwhere = 1\n"}) {
        CHECK_FALSE(read_world_config(world_section(std::string{"seed = 4\n"} + bad), paths()));
    }
}

TEST_CASE("the world module writes the ground it is asked for", "[world_module]") {
    const ws::testing::TempDir dir{"world_module_export"};
    const ws::engine::ModulePaths here{.config_dir = dir.path(), .var = dir.path()};
    Host h;
    ws::engine::ModuleHost host(h.catalog, *h.logger, *h.reporter, here);
    REQUIRE(host.start(
        parse(config_text(std::string{small_planet} + "[modules.world.surface]\nedge_m = 2\n"
                                                      "patch_size_m = 16\n[modules.world.export]\n"
                                                      "latitude_deg = 30\nlongitude_deg = 60\n"
                                                      "extent_m = 4\n"))));
    const auto file = dir.path() / "export" / "ground.ply";
    REQUIRE(std::filesystem::exists(file));
    CHECK(std::filesystem::file_size(file) > 1000);
    const std::string report = h.reporter->make("test").render();
    CHECK(report.contains("ground export"));
    CHECK(report.contains("built, 0 read"));
    host.stop();
}

TEST_CASE("world config reads the tectonics table", "[world_module]") {
    const WorldConfig c = unwrap(read_world_config(
        world_section("seed = 4\n[modules.world.tectonics]\ncells = 642\nplates = 5\n"
                      "continental_fraction = 0.4\nduration_myr = 40\n"
                      "max_speed_deg_per_myr = 0.5\nrift_interval_myr = 90\n"),
        paths()));
    const ws::tectonics::Settings& t = c.generation.tectonics;
    CHECK(t.cells == 642);
    CHECK(t.plates == 5);
    CHECK(t.continental_fraction == 0.4);
    CHECK(t.duration_myr == 40.0);
    CHECK(t.max_speed_deg_per_myr == 0.5);
    CHECK(t.rift_interval_myr == 90.0);
}

TEST_CASE("the world module generates its planet once and maps it", "[world_module]") {
    const ws::testing::TempDir dir{"world_module"};
    const ws::engine::ModulePaths here{.config_dir = dir.path(), .var = dir.path()};
    const auto file = dir.path() / "world" / "planet.wsterrain";
    std::uint64_t generated = 0;
    {
        Host h;
        ws::engine::ModuleHost host(h.catalog, *h.logger, *h.reporter, here);
        REQUIRE(host.start(parse(config_text(std::string{small_planet}))));
        CHECK(std::filesystem::exists(file));
        auto* world = dynamic_cast<WorldModule*>(host.find("world"));
        REQUIRE(world != nullptr);
        generated = unwrap(world->store().latest_edit_sequence());
        CHECK(generated > 4);

        const auto report = h.reporter->make("test");
        CHECK(report.render().contains("generated this run"));
        REQUIRE(report.attachments().size() == 1);
        CHECK(report.attachments().front().name == "world-map.png");
        CHECK(report.render().contains(": 32x16 from depth"));
        host.stop();
    }
    {
        Host h;
        ws::engine::ModuleHost host(h.catalog, *h.logger, *h.reporter, here);
        REQUIRE(host.start(parse(config_text(std::string{small_planet}))));
        auto* world = dynamic_cast<WorldModule*>(host.find("world"));
        REQUIRE(world != nullptr);
        CHECK(unwrap(world->store().latest_edit_sequence()) == generated);
        CHECK_FALSE(h.reporter->make("test").render().contains("generated this run"));
        host.stop();
    }
}

TEST_CASE("the world module refuses a file holding another planet", "[world_module]") {
    const ws::testing::TempDir dir{"world_module_mismatch"};
    const ws::engine::ModulePaths here{.config_dir = dir.path(), .var = dir.path()};
    {
        Host h;
        ws::engine::ModuleHost host(h.catalog, *h.logger, *h.reporter, here);
        REQUIRE(host.start(parse(config_text(std::string{small_planet}))));
        host.stop();
    }
    for (const std::string& changed :
         {std::string{"seed = 12\nradius_m = 1000\nheadroom_m = 200\nrelief_m = 80\n"},
          std::string{"seed = 11\nradius_m = 1000\nheadroom_m = 200\nrelief_m = 90\n"}}) {
        Host h;
        ws::engine::ModuleHost host(h.catalog, *h.logger, *h.reporter, here);
        const auto started = host.start(parse(config_text(changed + "map_width = 0\n")));
        REQUIRE_FALSE(started);
        CHECK(started.error().code == ws::ErrorCode::InitFailed);
    }
}
