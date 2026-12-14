#include <ws/climate/biome.hpp>

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cstddef>

namespace ws::climate {

namespace {

// Scales turning each threshold into steps of comparable meaning.
constexpr double degrees_step = 4.0;
constexpr double height_step_km = 0.1;
// ln(1.35): a third more or less rain.
constexpr double rain_step = 0.3;
constexpr double smallest_margin = 1e-3;

// Tracks the decisions taken: the biome, and the least margin of any.
class Decision {
public:
    // Whether `value` lies at or above `threshold`, noting how far it lies from it.
    bool at_least(double value, double threshold, double step) {
        margin_ = std::min(margin_, std::abs(value - threshold) / step);
        return value >= threshold;
    }

    // Whether rain reaches `threshold`, compared by ratio.
    bool rain_at_least(double mm, double threshold) {
        const double ratio = dmath::log(std::max(mm, 1.0) / std::max(threshold, 1.0));
        margin_ = std::min(margin_, std::abs(ratio) / rain_step);
        return ratio >= 0.0;
    }

    [[nodiscard]] Classified is(Biome biome) const noexcept {
        return {.biome = biome, .margin = std::max(margin_, smallest_margin)};
    }

private:
    double margin_ = 1e9;
};

constexpr std::array<std::string_view, biome_count> names{"ice sheet",
                                                          "tundra",
                                                          "boreal forest",
                                                          "temperate grassland",
                                                          "temperate forest",
                                                          "temperate rainforest",
                                                          "shrubland",
                                                          "cold desert",
                                                          "hot desert",
                                                          "savanna",
                                                          "tropical seasonal forest",
                                                          "tropical rainforest",
                                                          "shelf",
                                                          "deep sea"};

} // namespace

std::string_view name(Biome biome) noexcept {
    const auto i = static_cast<std::size_t>(biome);
    return i < names.size() ? names.at(i) : "unknown";
}

Classified classify(const Climate& c, double height_km) {
    Decision d;
    if (!d.at_least(height_km, 0.0, height_step_km)) {
        return d.at_least(height_km, -shelf_depth_km, height_step_km) ? d.is(Biome::Shelf)
                                                                      : d.is(Biome::DeepSea);
    }
    // No month thaws, or summers too short and cool for trees.
    if (!d.at_least(c.warmest_c, 0.0, degrees_step)) {
        return d.is(Biome::IceSheet);
    }
    if (!d.at_least(c.warmest_c, 10.0, degrees_step)) {
        return d.is(Biome::Tundra);
    }
    // Koppen's dryness threshold: warmer places lose more to evaporation.
    const double dry = std::max((20.0 * c.mean_c) + 280.0, 100.0);
    if (!d.rain_at_least(c.precipitation_mm, 0.5 * dry)) {
        return d.is(d.at_least(c.mean_c, 18.0, degrees_step) ? Biome::HotDesert
                                                             : Biome::ColdDesert);
    }
    if (!d.rain_at_least(c.precipitation_mm, dry)) {
        return d.is(d.at_least(c.mean_c, 18.0, degrees_step) ? Biome::Savanna
                                                             : Biome::TemperateGrassland);
    }
    if (d.at_least(c.coldest_c, 18.0, degrees_step)) {
        if (d.rain_at_least(c.precipitation_mm, 2000.0)) {
            return d.is(Biome::TropicalRainforest);
        }
        return d.is(d.rain_at_least(c.precipitation_mm, 1200.0) ? Biome::TropicalSeasonalForest
                                                                : Biome::Savanna);
    }
    if (d.at_least(c.coldest_c, -3.0, degrees_step)) {
        if (d.rain_at_least(c.precipitation_mm, 2000.0)) {
            return d.is(Biome::TemperateRainforest);
        }
        if (!d.rain_at_least(c.precipitation_mm, 1.5 * dry)) {
            return d.is(d.at_least(c.mean_c, 12.0, degrees_step) ? Biome::Shrubland
                                                                 : Biome::TemperateGrassland);
        }
        return d.is(Biome::TemperateForest);
    }
    return d.is(d.at_least(c.fourth_warmest_c, 10.0, degrees_step) ? Biome::TemperateForest
                                                                   : Biome::BorealForest);
}

} // namespace ws::climate
