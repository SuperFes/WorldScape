#include <ws/world_module/world_module.hpp>

#include <ws/core/assert.hpp>
#include <ws/core/file.hpp>
#include <ws/core/log.hpp>
#include <ws/core/parallel.hpp>
#include <ws/dmath/math.hpp>
#include <ws/image/image.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <string_view>
#include <system_error>

namespace ws::world_module {

namespace {

constexpr std::array<std::string_view, 15> known_keys{
    "file",      "seed",        "radius_m",     "headroom_m", "leaf_size_m",
    "relief_m",  "sea_level_m", "soil_depth_m", "map_width",  "threads",
    "tectonics", "climate",     "rivers",       "surface",    "export"};

constexpr std::array<std::string_view, 2> surface_keys{"edge_m", "patch_size_m"};

constexpr std::array<std::string_view, 6> export_keys{"latitude_deg", "longitude_deg", "extent_m",
                                                      "file",         "lod_eye_m",     "lod_file"};

constexpr std::array<std::string_view, 6> tectonics_keys{"cells",
                                                         "plates",
                                                         "continental_fraction",
                                                         "duration_myr",
                                                         "max_speed_deg_per_myr",
                                                         "rift_interval_myr"};

constexpr std::array<std::string_view, 5> climate_keys{
    "cells", "axial_tilt_deg", "rotation_period_h", "retrograde", "temperature_offset_c"};

constexpr std::array<std::string_view, 2> river_keys{"cells", "min_discharge_m3s"};

// Reads settings in turn and keeps the first failure, so a section is checked once at the end.
class Settings {
public:
    explicit Settings(const Config& config) : config_(config) {}

    template <typename T>
    T get(std::string_view key) {
        return take(config_.get<T>(key));
    }
    template <typename T>
    T get_or(std::string_view key, T fallback) {
        return take(config_.get_or<T>(key, std::move(fallback)));
    }
    [[nodiscard]] Status status() const {
        if (error_) {
            return std::unexpected{*error_};
        }
        return {};
    }

private:
    template <typename T>
    T take(Result<T> value) {
        if (!value) {
            if (!error_) {
                error_ = std::move(value.error());
            }
            return T{};
        }
        return std::move(*value);
    }

    const Config& config_;
    std::optional<Error> error_;
};

double elapsed_ms(std::chrono::steady_clock::time_point since) {
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - since)
        .count();
}

// Opens the planet's file, or creates it when there is none yet; an existing file must hold the
// planet the config describes.
Result<terrain_store::TerrainStore> open_or_create(const std::filesystem::path& file,
                                                   const terrain_store::PlanetIdentity& planet,
                                                   log::ChannelId channel) {
    std::error_code ec;
    if (std::filesystem::exists(file, ec)) {
        auto store = terrain_store::TerrainStore::open(file);
        if (!store) {
            return store;
        }
        if (store->planet() != planet) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("'{}' holds planet {} with seed {}, but the config "
                                          "describes {} with seed {}",
                                          file.string(), store->planet().frame.describe(),
                                          store->planet().seed, planet.frame.describe(),
                                          planet.seed));
        }
        log::info(channel, "opened {}", file.string());
        return store;
    }
    if (ec) {
        return make_error(ErrorCode::Io,
                          std::format("cannot check '{}': {}", file.string(), ec.message()));
    }
    std::filesystem::create_directories(file.parent_path(), ec);
    if (ec) {
        return make_error(ErrorCode::Io, std::format("cannot create '{}': {}",
                                                     file.parent_path().string(), ec.message()));
    }
    log::info(channel, "creating {}", file.string());
    return terrain_store::TerrainStore::create(file, planet);
}

// The [tectonics] table; anything left out keeps the simulation's defaults.
Result<tectonics::Settings> read_tectonics(const Config& section) {
    auto table = section.section_or_empty("tectonics");
    if (!table) {
        return std::unexpected{std::move(table.error())};
    }
    if (auto known = table->check_keys(tectonics_keys); !known) {
        return std::unexpected{std::move(known.error())};
    }
    const tectonics::Settings defaults;
    Settings read{*table};
    const auto cells =
        read.get_or<std::int64_t>("cells", static_cast<std::int64_t>(defaults.cells));
    const auto plates = read.get_or<std::int64_t>("plates", defaults.plates);
    tectonics::Settings out = defaults;
    out.continental_fraction =
        read.get_or<double>("continental_fraction", defaults.continental_fraction);
    out.duration_myr = read.get_or<double>("duration_myr", defaults.duration_myr);
    out.max_speed_deg_per_myr =
        read.get_or<double>("max_speed_deg_per_myr", defaults.max_speed_deg_per_myr);
    out.rift_interval_myr = read.get_or<double>("rift_interval_myr", defaults.rift_interval_myr);
    if (auto status = read.status(); !status) {
        return std::unexpected{std::move(status.error())};
    }
    constexpr std::int64_t most_plates = 1 << 16;
    if (cells < 0 || plates < 0 || plates > most_plates) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}.cells' and '{}.plates' must not be negative",
                                      table->source(), table->prefix(), table->prefix()));
    }
    out.cells = static_cast<std::uint64_t>(cells);
    out.plates = static_cast<int>(plates);
    return out;
}

// The [climate] table; anything left out keeps Earth's.
Result<climate::Settings> read_climate(const Config& section) {
    auto table = section.section_or_empty("climate");
    if (!table) {
        return std::unexpected{std::move(table.error())};
    }
    if (auto known = table->check_keys(climate_keys); !known) {
        return std::unexpected{std::move(known.error())};
    }
    const climate::Settings defaults;
    Settings read{*table};
    const auto cells =
        read.get_or<std::int64_t>("cells", static_cast<std::int64_t>(defaults.cells));
    climate::Settings out = defaults;
    out.axial_tilt_deg = read.get_or<double>("axial_tilt_deg", defaults.axial_tilt_deg);
    out.rotation_period_h = read.get_or<double>("rotation_period_h", defaults.rotation_period_h);
    out.retrograde = read.get_or<bool>("retrograde", defaults.retrograde);
    out.temperature_offset_c =
        read.get_or<double>("temperature_offset_c", defaults.temperature_offset_c);
    if (auto status = read.status(); !status) {
        return std::unexpected{std::move(status.error())};
    }
    if (cells < 0) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("{}: '{}.cells' must not be negative", table->source(), table->prefix()));
    }
    out.cells = static_cast<std::uint64_t>(cells);
    return out;
}

// The [rivers] table; anything left out keeps the defaults.
Result<world::RiverSettings> read_rivers(const Config& section) {
    auto table = section.section_or_empty("rivers");
    if (!table) {
        return std::unexpected{std::move(table.error())};
    }
    if (auto known = table->check_keys(river_keys); !known) {
        return std::unexpected{std::move(known.error())};
    }
    const world::RiverSettings defaults;
    Settings read{*table};
    const auto cells =
        read.get_or<std::int64_t>("cells", static_cast<std::int64_t>(defaults.cells));
    world::RiverSettings out = defaults;
    out.min_discharge_m3s = read.get_or<double>("min_discharge_m3s", defaults.min_discharge_m3s);
    if (auto status = read.status(); !status) {
        return std::unexpected{std::move(status.error())};
    }
    if (cells < 0) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("{}: '{}.cells' must not be negative", table->source(), table->prefix()));
    }
    out.cells = static_cast<std::uint64_t>(cells);
    return out;
}

Result<world::SurfaceSettings> read_surface(const Config& section) {
    auto table = section.section_or_empty("surface");
    if (!table) {
        return std::unexpected{std::move(table.error())};
    }
    if (auto known = table->check_keys(surface_keys); !known) {
        return std::unexpected{std::move(known.error())};
    }
    const world::SurfaceSettings defaults;
    Settings read{*table};
    const world::SurfaceSettings out{
        .edge_m = read.get_or<double>("edge_m", defaults.edge_m),
        .patch_size_m = read.get_or<double>("patch_size_m", defaults.patch_size_m)};
    if (auto status = read.status(); !status) {
        return std::unexpected{std::move(status.error())};
    }
    // The patch size must also be a cell of the planet's octree, checked when the surface opens.
    if (!(out.edge_m > 0.0) || !(out.patch_size_m >= 4.0 * out.edge_m) ||
        !std::isfinite(out.patch_size_m)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}' needs a positive edge_m and a patch_size_m at "
                                      "least four edges wide",
                                      table->source(), table->prefix()));
    }
    return out;
}

// Writes the file, making its directory first.
Status write_into(const std::filesystem::path& file, std::span<const std::byte> data) {
    std::error_code ec;
    std::filesystem::create_directories(file.parent_path(), ec);
    if (ec) {
        return make_error(ErrorCode::Io, std::format("cannot create {}: {}",
                                                     file.parent_path().string(), ec.message()));
    }
    if (auto written = write_file(file, data); !written) {
        return std::unexpected{std::move(written.error())};
    }
    return {};
}

Result<WorldConfig::GroundExport> read_export(const Config& section,
                                              const engine::ModulePaths& paths) {
    auto table = section.section_or_empty("export");
    if (!table) {
        return std::unexpected{std::move(table.error())};
    }
    if (auto known = table->check_keys(export_keys); !known) {
        return std::unexpected{std::move(known.error())};
    }
    Settings read{*table};
    WorldConfig::GroundExport out{
        .latitude_deg = read.get_or<double>("latitude_deg", 0.0),
        .longitude_deg = read.get_or<double>("longitude_deg", 0.0),
        .extent_m = read.get_or<double>("extent_m", 0.0),
        .file = std::filesystem::path{read.get_or<std::string>("file", "export/ground.ply")},
        .lod_eye_m = read.get_or<double>("lod_eye_m", 0.0),
        .lod_file =
            std::filesystem::path{read.get_or<std::string>("lod_file", "export/ground-lod.ply")}};
    if (auto status = read.status(); !status) {
        return std::unexpected{std::move(status.error())};
    }
    if (!(std::abs(out.latitude_deg) <= 90.0) || !(std::abs(out.longitude_deg) <= 180.0) ||
        !(out.extent_m >= 0.0) || !std::isfinite(out.extent_m) || !(out.lod_eye_m >= 0.0) ||
        !std::isfinite(out.lod_eye_m)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}' needs latitude_deg within 90, longitude_deg "
                                      "within 180, and extent_m and lod_eye_m not negative",
                                      table->source(), table->prefix()));
    }
    for (std::filesystem::path* file : {&out.file, &out.lod_file}) {
        if (file->is_relative()) {
            *file = (paths.var / *file).lexically_normal();
        }
    }
    return out;
}

} // namespace

Result<WorldConfig> read_world_config(const Config& section, const engine::ModulePaths& paths) {
    if (auto known = section.check_keys(known_keys); !known) {
        return std::unexpected{std::move(known.error())};
    }
    Settings read{section};
    const auto file = read.get_or<std::string>("file", "world/planet.wsterrain");
    const auto seed = read.get<std::int64_t>("seed");
    const auto radius = read.get_or<double>("radius_m", 12'500.0);
    const auto headroom = read.get_or<double>("headroom_m", 3'000.0);
    const auto leaf = read.get_or<double>("leaf_size_m", 0.25);
    const auto relief = read.get_or<double>("relief_m", 1'000.0);
    const auto sea = read.get_or<double>("sea_level_m", 0.0);
    const auto soil = read.get_or<double>("soil_depth_m", 2.0);
    const auto map_width = read.get_or<std::int64_t>("map_width", 1024);
    const auto threads = read.get_or<std::int64_t>("threads", 0);
    if (auto status = read.status(); !status) {
        return std::unexpected{std::move(status.error())};
    }
    auto plates = read_tectonics(section);
    if (!plates) {
        return std::unexpected{std::move(plates.error())};
    }
    auto climate = read_climate(section);
    if (!climate) {
        return std::unexpected{std::move(climate.error())};
    }
    auto rivers = read_rivers(section);
    if (!rivers) {
        return std::unexpected{std::move(rivers.error())};
    }
    auto surface = read_surface(section);
    if (!surface) {
        return std::unexpected{std::move(surface.error())};
    }
    auto ground_export = read_export(section, paths);
    if (!ground_export) {
        return std::unexpected{std::move(ground_export.error())};
    }
    if (seed < 0) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("{}: '{}.seed' must not be negative", section.source(), section.prefix()));
    }
    constexpr std::int64_t widest_map = 1 << 15;
    if (map_width < 0 || map_width > widest_map || map_width % 2 != 0 || map_width == 1) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}.map_width' must be 0 or an even width up to {}",
                                      section.source(), section.prefix(), widest_map));
    }
    constexpr std::int64_t most_threads = 1024;
    if (threads < 0 || threads > most_threads) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{}: '{}.threads' must be 0 for one per hardware thread, or "
                                      "up to {}",
                                      section.source(), section.prefix(), most_threads));
    }
    WorldConfig config{
        .file = std::filesystem::path{file},
        .seed = static_cast<std::uint64_t>(seed),
        .extent = {.radius_m = radius, .headroom_m = headroom, .leaf_size_m = leaf},
        .generation = {.radius_m = radius,
                       .relief_m = relief,
                       .tectonics = *plates,
                       .sea_level_m = sea,
                       .soil_depth_m = soil,
                       .climate = *climate,
                       .rivers = *rivers},
        .surface = *surface,
        .ground_export = std::move(*ground_export),
        .map_width = static_cast<std::uint32_t>(map_width),
        .threads = static_cast<unsigned>(threads),
    };
    if (config.file.is_relative()) {
        config.file = (paths.var / config.file).lexically_normal();
    }
    if (auto valid = world::validate(config.generation); !valid) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("{}: '{}': {}", section.source(), section.prefix(), valid.error().message));
    }
    return config;
}

Status WorldModule::start(engine::ModuleContext& context) {
    auto config = read_world_config(context.config(), context.paths());
    if (!config) {
        return std::unexpected{std::move(config.error())};
    }
    auto frame = spatial::OctreeFrame::for_planet({}, config->extent);
    if (!frame) {
        return std::unexpected{std::move(frame.error())};
    }
    auto store =
        open_or_create(config->file, {.frame = *frame, .seed = config->seed}, context.channel());
    if (!store) {
        return std::unexpected{std::move(store.error())};
    }
    store_ = std::make_unique<terrain_store::TerrainStore>(std::move(*store));
    operations_ = std::make_unique<world::OperationCache>();

    const auto generating = std::chrono::steady_clock::now();
    auto generated = world::generate(*store_, config->generation);
    if (!generated) {
        return std::unexpected{std::move(generated.error())};
    }
    generated_ = *generated;
    log::info(context.channel(), "{} in {:.1f} ms",
              generated->created ? std::format("generated {} operations", generated->operations)
                                 : std::string{"planet already generated"},
              elapsed_ms(generating));

    if (config->map_width > 0) {
        const auto drawing = std::chrono::steady_clock::now();
        auto map = world::render_map(*store_, *operations_,
                                     {.width = config->map_width,
                                      .radius_m = config->generation.radius_m,
                                      .relief_m = config->generation.relief_m,
                                      .sea_level_m = config->generation.sea_level_m,
                                      .threads = config->threads});
        if (!map) {
            return std::unexpected{std::move(map.error())};
        }
        map_png_ = image::encode_png(map->image);
        map_ = std::move(*map);
        log::info(context.channel(), "map drawn in {:.1f} ms on {} threads", elapsed_ms(drawing),
                  resolve_threads(config->threads));
    }
    if (config->ground_export.extent_m > 0.0) {
        if (auto exported = export_ground(*config, context.channel()); !exported) {
            return std::unexpected{std::move(exported.error())};
        }
    }
    config_ = std::move(*config);

    reporter_ = &context.reporter();
    provider_ = reporter_->add_provider([this](report::Report& report) {
        if (!map_png_.empty()) {
            report.attach("world-map.png", map_png_);
        }
    });
    return {};
}

Status WorldModule::export_ground(const WorldConfig& config, log::ChannelId channel) {
    const auto started = std::chrono::steady_clock::now();
    auto surface = world::PlanetSurface::open(*store_, *operations_, config.surface);
    if (!surface) {
        return std::unexpected{std::move(surface.error())};
    }
    const WorldConfig::GroundExport& where = config.ground_export;
    constexpr double radians = std::numbers::pi / 180.0;
    const dmath::SinCos lat = dmath::sincos(where.latitude_deg * radians);
    const dmath::SinCos lon = dmath::sincos(where.longitude_deg * radians);
    auto exported = world::export_ground(
        *surface, {.x = lat.cos * lon.cos, .y = lat.cos * lon.sin, .z = lat.sin}, where.extent_m,
        config.threads);
    if (!exported) {
        return std::unexpected{std::move(exported.error())};
    }
    if (auto written = write_into(where.file, exported->ply); !written) {
        return written;
    }
    exported->ply.clear();
    exported_ = ExportDone{
        .summary = std::move(*exported), .ms = elapsed_ms(started), .patches = surface->counters()};
    log::info(channel,
              "ground within {} m of latitude {}, longitude {} written to {} in {:.1f} ms: {} "
              "triangles",
              where.extent_m, where.latitude_deg, where.longitude_deg, where.file.string(),
              exported_->ms, exported_->summary.triangles);
    if (where.lod_eye_m > 0.0) {
        return export_lod(config, *surface,
                          {.x = lat.cos * lon.cos, .y = lat.cos * lon.sin, .z = lat.sin}, channel);
    }
    return {};
}

Status WorldModule::export_lod(const WorldConfig& config, world::PlanetSurface& surface,
                               const dmath::Vec3& direction, log::ChannelId channel) {
    const auto started = std::chrono::steady_clock::now();
    const WorldConfig::GroundExport& where = config.ground_export;
    auto exported =
        world::export_lod(surface, direction, where.extent_m, where.lod_eye_m, config.threads);
    if (!exported) {
        return std::unexpected{std::move(exported.error())};
    }
    if (auto written = write_into(where.lod_file, exported->file.ply); !written) {
        return written;
    }
    exported->file.ply.clear();
    lod_exported_ = LodDone{.summary = std::move(*exported), .ms = elapsed_ms(started)};
    log::info(channel, "ground as seen from {} m up written to {} in {:.1f} ms: {} of {} triangles",
              where.lod_eye_m, where.lod_file.string(), lod_exported_->ms,
              lod_exported_->summary.file.triangles, lod_exported_->summary.full_triangles);
    return {};
}

void WorldModule::stop() noexcept {
    if (reporter_ != nullptr) {
        reporter_->remove_provider(provider_);
        reporter_ = nullptr;
    }
    operations_.reset();
    store_.reset();
}

void WorldModule::report(report::Section& section) const {
    if (!config_ || !store_) {
        section.add("state", "not running");
        return;
    }
    section.add("file", config_->file.string());
    section.add("planet", store_->planet().frame.describe());
    section.add("seed", std::to_string(store_->planet().seed));
    section.add("generation", std::format("radius {} m, relief {} m, generator {}{}",
                                          config_->generation.radius_m,
                                          config_->generation.relief_m, world::generator_version,
                                          generated_.created ? ", generated this run" : ""));
    section.add("store", store_->describe());
    const auto cached = operations_->stats();
    section.add("decoded operations",
                std::format("{} kept in {} bytes, {} hits, {} misses", cached.entries, cached.bytes,
                            cached.hits, cached.misses));
    if (exported_) {
        const auto& e = *exported_;
        section.add(
            "ground export",
            std::format(
                "{} at latitude {}, longitude {}, within {} m: {} vertices, {} triangles, {} "
                "joined across patches, in {:.1f} ms",
                config_->ground_export.file.string(), config_->ground_export.latitude_deg,
                config_->ground_export.longitude_deg, config_->ground_export.extent_m,
                e.summary.vertices, e.summary.triangles, e.summary.joined, e.ms));
        section.add("ground patches",
                    std::format("{} built, {} read, {} rebuilt from another recipe, {} edits "
                                "applied",
                                e.patches.built, e.patches.read, e.patches.stale, e.patches.edits));
    }
    if (lod_exported_) {
        const auto& e = *lod_exported_;
        std::string levels;
        for (std::size_t l = 0; l < e.summary.triangles_by_level.size(); ++l) {
            levels += std::format("{}{}", l == 0 ? "" : ", ", e.summary.triangles_by_level[l]);
        }
        section.add("ground lod export",
                    std::format("{} from {} m up: {} of {} full-detail triangles drawn, by level "
                                "[{}], top level {}, in {:.1f} ms",
                                config_->ground_export.lod_file.string(),
                                config_->ground_export.lod_eye_m, e.summary.file.triangles,
                                e.summary.full_triangles, levels, e.summary.top, e.ms));
        section.add("ground lod groups",
                    std::format("{} built, {} read, {} kept after edits, {} stale, {} patches; "
                                "{} rounds: {:.0f} ms finding inputs, {:.0f} ms simplifying, "
                                "{:.0f} ms storing",
                                e.summary.groups.built, e.summary.groups.read,
                                e.summary.groups.kept, e.summary.groups.stale,
                                e.summary.groups.patches, e.summary.groups.rounds,
                                e.summary.groups.plan_ms, e.summary.groups.simplify_ms,
                                e.summary.groups.store_ms));
    }
    if (map_) {
        section.add("map", std::format("{}x{} from depth {}, {} chunks read, ground {:.1f} to "
                                       "{:.1f} m, sea level {} m",
                                       map_->image.width(), map_->image.height(), map_->depth,
                                       map_->chunks, map_->lowest_m, map_->highest_m,
                                       config_->generation.sea_level_m));
        if (map_->open_columns + map_->buried_columns > 0) {
            section.add("map problems",
                        std::format("{} columns found no ground, {} were buried to the top",
                                    map_->open_columns, map_->buried_columns));
        }
    }
}

terrain_store::TerrainStore& WorldModule::store() {
    WS_ASSERT(store_ != nullptr, "the world module is not running");
    return *store_;
}

const WorldConfig& WorldModule::config() const {
    WS_ASSERT(config_.has_value(), "the world module is not running");
    return *config_;
}

engine::ModuleInfo world_module_info() {
    return engine::ModuleInfo{
        .name = "world",
        .description = "the planet: its stored history and terrain, generated on first use",
        .requires_modules = {},
        .optional_modules = {},
        .create = [] { return std::make_unique<WorldModule>(); },
    };
}

} // namespace ws::world_module
