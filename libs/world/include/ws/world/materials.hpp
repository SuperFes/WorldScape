#pragma once

#include <ws/climate/biome.hpp>
#include <ws/image/image.hpp>
#include <ws/terrain/sample.hpp>

#include <cstddef>
#include <optional>
#include <string_view>

namespace ws::world {

// Materials generation lays down: bedrock beneath everything, and over it the ground each biome
// leaves at the surface, one material per biome so what grows there can be told from the ground.
inline constexpr terrain::MaterialId bedrock = 1;

[[nodiscard]] constexpr terrain::MaterialId surface_material(climate::Biome biome) noexcept {
    return static_cast<terrain::MaterialId>(2 + static_cast<std::size_t>(biome));
}
// The sand and gravel rivers run over; maps draw it as the water flowing over it.
inline constexpr terrain::MaterialId riverbed =
    static_cast<terrain::MaterialId>(2 + climate::biome_count);
// The silt still water settles over in the loops rivers abandon; maps draw it as the water
// standing on it.
inline constexpr terrain::MaterialId lakebed =
    static_cast<terrain::MaterialId>(3 + climate::biome_count);

struct MaterialInfo {
    std::string_view name;
    // How the material is drawn on maps.
    image::Rgb colour;
};

// Nothing for a material generation does not lay down.
[[nodiscard]] std::optional<MaterialInfo> describe_material(terrain::MaterialId material);

} // namespace ws::world
