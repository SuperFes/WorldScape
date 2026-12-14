#pragma once

#include <ws/core/result.hpp>
#include <ws/image/image.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/world/operation_cache.hpp>

#include <cstddef>
#include <cstdint>
#include <map>

namespace ws::world {

struct MapSettings {
    // The map is width x width/2, longitude across and latitude down.
    std::uint32_t width = 1024;
    // Heights are measured from this sphere and coloured over +-relief.
    double radius_m = 0.0;
    double relief_m = 0.0;
    // Height of the sea above the radius; ground below it is drawn as sea floor.
    double sea_level_m = 0.0;
    // Threads tracing columns; zero for one per hardware thread. The map is the same for any.
    unsigned threads = 0;
};

struct Map {
    image::Image image;
    // The chunk depth read, the coarsest whose samples are no farther apart than the map's pixels.
    std::uint8_t depth = 0;
    // Chunks read through the history, each materialized and stored if it was not yet current.
    std::size_t chunks = 0;
    double lowest_m = 0.0;
    double highest_m = 0.0;
    // Columns where no ground was found, or where the ground reached the top of the octree.
    std::size_t open_columns = 0;
    std::size_t buried_columns = 0;
    // Columns by the material of the ground they meet.
    std::map<terrain::MaterialId, std::size_t> ground_materials;
};

// A shaded relief map of the planet as stored, coloured by the ground's material: every column is
// traced down through the materialized chunks until it meets the ground, so it shows the world, not
// the generator. Operations are decoded through `operations`, which holds this store's history.
[[nodiscard]] Result<Map> render_map(terrain_store::TerrainStore& store, OperationCache& operations,
                                     const MapSettings& settings);

} // namespace ws::world
