#include <ws/world/materials.hpp>

#include <array>

namespace ws::world {

namespace {

constexpr std::array<image::Rgb, climate::biome_count> biome_colours{{
    {.r = 238, .g = 242, .b = 248}, // ice sheet
    {.r = 150, .g = 148, .b = 118}, // tundra
    {.r = 52, .g = 92, .b = 64},    // boreal forest
    {.r = 172, .g = 178, .b = 102}, // temperate grassland
    {.r = 74, .g = 122, .b = 52},   // temperate forest
    {.r = 40, .g = 104, .b = 66},   // temperate rainforest
    {.r = 158, .g = 148, .b = 92},  // shrubland
    {.r = 184, .g = 172, .b = 142}, // cold desert
    {.r = 228, .g = 202, .b = 142}, // hot desert
    {.r = 192, .g = 178, .b = 92},  // savanna
    {.r = 96, .g = 142, .b = 52},   // tropical seasonal forest
    {.r = 32, .g = 112, .b = 44},   // tropical rainforest
    {.r = 204, .g = 192, .b = 152}, // shelf
    {.r = 92, .g = 92, .b = 104},   // deep sea
}};

} // namespace

std::optional<MaterialInfo> describe_material(terrain::MaterialId material) {
    if (material == bedrock) {
        return MaterialInfo{.name = "bedrock", .colour = {.r = 130, .g = 124, .b = 118}};
    }
    if (material == riverbed) {
        return MaterialInfo{.name = "riverbed", .colour = {.r = 52, .g = 108, .b = 178}};
    }
    if (material == lakebed) {
        return MaterialInfo{.name = "lakebed", .colour = {.r = 40, .g = 88, .b = 142}};
    }
    const auto first = surface_material(climate::Biome::IceSheet);
    if (material < first) {
        return std::nullopt;
    }
    const std::size_t index = material - first;
    if (index >= climate::biome_count) {
        return std::nullopt;
    }
    const auto biome = static_cast<climate::Biome>(index);
    return MaterialInfo{.name = climate::name(biome),
                        .colour = biome_colours.at(static_cast<std::size_t>(biome))};
}

} // namespace ws::world
