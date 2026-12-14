#pragma once

#include <ws/climate/biome.hpp>
#include <ws/geodesic/grid.hpp>
#include <ws/model/operation.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::world {

struct CoatSettings {
    double radius_m = 0.0;
    // How far above and below the radius the coats reach: past the highest and lowest ground.
    double band_m = 0.0;
    // How deep each biome's ground lies over the bedrock.
    double depth_m = 0.0;
    // The finest detail borders fray to.
    double leaf_size_m = 0.0;
    std::uint64_t seed = 0;
};

// The surface painted by biome, one coat per region of cells sharing a biome. The largest region
// coats the whole surface first; every other is painted after each region lying between it and
// the largest, across the outline facing that way, so what it encloses (lakes in a forest, a
// forest's clearings) is painted again over it afterwards. Neighbours share their borders exactly,
// simplified once for both, so the coats tile the surface; each border then frays into the region
// painted before it by up to half a cell.
struct Coats {
    std::vector<model::SurfacePaint> paints;
    std::size_t regions = 0;
    std::size_t vertices = 0;
    // Regions left unpainted because no outline of them could be drawn without crossing itself;
    // they keep the coat of the region they lie in.
    std::size_t dropped = 0;
};

// `cells` holds each grid cell's biome and how firmly it holds it.
[[nodiscard]] Coats biome_coats(const geodesic::Grid& grid,
                                std::span<const climate::Classified> cells,
                                const CoatSettings& settings);

} // namespace ws::world
