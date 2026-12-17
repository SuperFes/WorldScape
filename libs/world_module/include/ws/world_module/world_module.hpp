#pragma once

#include <ws/core/config.hpp>
#include <ws/core/log.hpp>
#include <ws/core/result.hpp>
#include <ws/engine/module.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/world/generation.hpp>
#include <ws/world/map.hpp>
#include <ws/world/operation_cache.hpp>
#include <ws/world/surface.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <string_view>
#include <vector>

namespace ws::world_module {

// [modules.world]: which planet to keep, in which file.
struct WorldConfig {
    // Relative paths are inside the run's var directory.
    std::filesystem::path file;
    std::uint64_t seed = 0;
    spatial::PlanetExtent extent;
    world::GenerationSettings generation;
    // [modules.world.surface]: the ground as mesh.
    world::SurfaceSettings surface;
    // [modules.world.export]: ground written at startup for tools such as Blender.
    struct GroundExport {
        double latitude_deg = 0.0;
        double longitude_deg = 0.0;
        // How far around the point to write, in metres; 0 writes nothing.
        double extent_m = 0.0;
        // Relative paths are inside the run's var directory.
        std::filesystem::path file;
        // Also write the region as level of detail draws it for an eye this high above the
        // point, coloured by level; 0 writes none.
        double lod_eye_m = 0.0;
        std::filesystem::path lod_file;
    } ground_export;
    // Width of the map drawn at startup and attached to reports; 0 draws none.
    std::uint32_t map_width = 0;
    // Threads for work that spreads over them; zero for one per hardware thread.
    unsigned threads = 0;
};

// Every setting but `seed` has a default. Unknown settings, wrong types and values no planet can
// have are InvalidArgument.
[[nodiscard]] Result<WorldConfig> read_world_config(const Config& section,
                                                    const engine::ModulePaths& paths);

// Opens the planet's store, creating and generating it on first use, and draws its map.
class WorldModule final : public engine::Module {
public:
    Status start(engine::ModuleContext& context) override;
    void stop() noexcept override;
    void report(report::Section& section) const override;

    // Valid between start and stop.
    [[nodiscard]] terrain_store::TerrainStore& store();
    [[nodiscard]] const WorldConfig& config() const;

private:
    // Writes the ground the config names, keeping a summary for reports.
    [[nodiscard]] Status export_ground(const WorldConfig& config, log::ChannelId channel);
    [[nodiscard]] Status export_lod(const WorldConfig& config, world::PlanetSurface& surface,
                                    const dmath::Vec3& direction, log::ChannelId channel);

    std::optional<WorldConfig> config_;
    std::unique_ptr<terrain_store::TerrainStore> store_;
    std::unique_ptr<world::OperationCache> operations_;
    world::Generated generated_;
    std::optional<world::Map> map_;
    struct ExportDone {
        surface::Exported summary;
        double ms = 0.0;
        surface::PatchSource::Counters patches;
    };
    std::optional<ExportDone> exported_;
    struct LodDone {
        world::LodExport summary;
        double ms = 0.0;
    };
    std::optional<LodDone> lod_exported_;
    std::vector<std::byte> map_png_;
    report::Reporter* reporter_ = nullptr;
    report::Reporter::ProviderId provider_;
};

[[nodiscard]] engine::ModuleInfo world_module_info();

} // namespace ws::world_module
