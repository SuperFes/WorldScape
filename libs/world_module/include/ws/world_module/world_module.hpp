#pragma once

#include <ws/core/config.hpp>
#include <ws/core/result.hpp>
#include <ws/engine/module.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/world/generation.hpp>
#include <ws/world/map.hpp>
#include <ws/world/operation_cache.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <vector>

namespace ws::world_module {

// [modules.world]: which planet to keep, in which file.
struct WorldConfig {
    // Relative paths are inside the run's var directory.
    std::filesystem::path file;
    std::uint64_t seed = 0;
    spatial::PlanetExtent extent;
    world::GenerationSettings generation;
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
    std::optional<WorldConfig> config_;
    std::unique_ptr<terrain_store::TerrainStore> store_;
    std::unique_ptr<world::OperationCache> operations_;
    world::Generated generated_;
    std::optional<world::Map> map_;
    std::vector<std::byte> map_png_;
    report::Reporter* reporter_ = nullptr;
    report::Reporter::ProviderId provider_;
};

[[nodiscard]] engine::ModuleInfo world_module_info();

} // namespace ws::world_module
