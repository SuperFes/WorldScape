#pragma once

#include <cstdint>
#include <string_view>

namespace ws::climate {

// What a place's climate makes of it, decided as Whittaker and Koppen do: by how warm its
// summers get, how dry it is for its warmth, and how cold its winters are.
enum class Biome : std::uint8_t {
    IceSheet,
    Tundra,
    BorealForest,
    TemperateGrassland,
    TemperateForest,
    TemperateRainforest,
    Shrubland,
    ColdDesert,
    HotDesert,
    Savanna,
    TropicalSeasonalForest,
    TropicalRainforest,
    // Sea floor: the continental shelf, and the deep ocean beyond it.
    Shelf,
    DeepSea,
};

inline constexpr std::size_t biome_count = 14;

[[nodiscard]] std::string_view name(Biome biome) noexcept;

// Shelf ends this many kilometres below sea level.
inline constexpr double shelf_depth_km = 0.25;

// A place's climate over a year.
struct Climate {
    double mean_c = 0.0;
    double warmest_c = 0.0;
    double coldest_c = 0.0;
    // The fourth warmest month: whether summer lasts long enough for broadleaf forest.
    double fourth_warmest_c = 0.0;
    double precipitation_mm = 0.0;
    friend constexpr bool operator==(const Climate&, const Climate&) noexcept = default;
};

struct Classified {
    Biome biome = Biome::DeepSea;
    // How firmly the place holds its biome: how far, in steps of a few degrees, a few tenths of a
    // kilometre or a third more or less rain, its climate and height lie from the nearest change
    // of biome. Always positive.
    double margin = 0.0;
};

// The biome of a place `height_km` above sea level, negative under the sea.
[[nodiscard]] Classified classify(const Climate& climate, double height_km);

} // namespace ws::climate
