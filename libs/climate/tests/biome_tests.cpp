#include <ws/climate/biome.hpp>

#include <catch2/catch_test_macros.hpp>

using namespace ws::climate;

namespace {

Climate even(double mean_c, double swing_c, double rain_mm) {
    return {.mean_c = mean_c,
            .warmest_c = mean_c + swing_c,
            .coldest_c = mean_c - swing_c,
            .fourth_warmest_c = mean_c + (0.7 * swing_c),
            .precipitation_mm = rain_mm};
}

} // namespace

TEST_CASE("climates sort into the biomes they make", "[climate][biome]") {
    CHECK(classify(even(-25.0, 15.0, 200.0), 0.5).biome == Biome::IceSheet);
    CHECK(classify(even(-10.0, 15.0, 300.0), 0.2).biome == Biome::Tundra);
    CHECK(classify(even(-4.0, 16.0, 500.0), 0.2).biome == Biome::BorealForest);
    CHECK(classify(even(8.0, 14.0, 900.0), 0.2).biome == Biome::TemperateForest);
    CHECK(classify(even(10.0, 6.0, 2'600.0), 0.2).biome == Biome::TemperateRainforest);
    CHECK(classify(even(8.0, 12.0, 350.0), 0.2).biome == Biome::TemperateGrassland);
    CHECK(classify(even(16.0, 8.0, 650.0), 0.2).biome == Biome::Shrubland);
    CHECK(classify(even(10.0, 14.0, 120.0), 0.2).biome == Biome::ColdDesert);
    CHECK(classify(even(25.0, 8.0, 80.0), 0.2).biome == Biome::HotDesert);
    CHECK(classify(even(25.0, 3.0, 900.0), 0.2).biome == Biome::Savanna);
    CHECK(classify(even(26.0, 2.0, 1'500.0), 0.2).biome == Biome::TropicalSeasonalForest);
    CHECK(classify(even(27.0, 1.0, 2'800.0), 0.2).biome == Biome::TropicalRainforest);
    CHECK(classify(even(27.0, 1.0, 2'800.0), -0.1).biome == Biome::Shelf);
    CHECK(classify(even(27.0, 1.0, 2'800.0), -3.0).biome == Biome::DeepSea);
}

TEST_CASE("margins shrink toward the edge of a biome", "[climate][biome]") {
    const Classified deep = classify(even(27.0, 1.0, 2'800.0), -3.0);
    const Classified edge = classify(even(27.0, 1.0, 2'800.0), -0.26);
    CHECK(deep.biome == edge.biome);
    CHECK(edge.margin < deep.margin);
    CHECK(edge.margin > 0.0);
    // A summer just warm enough for trees is barely out of the tundra.
    const Classified treeline = classify(even(0.0, 10.05, 600.0), 0.3);
    CHECK(treeline.biome != Biome::Tundra);
    CHECK(treeline.margin < 0.05);
    // Exactly on a threshold still counts as a positive margin.
    CHECK(classify(even(0.0, 10.0, 600.0), 0.0).margin > 0.0);
}

TEST_CASE("every biome has a name", "[climate][biome]") {
    for (std::size_t i = 0; i < biome_count; ++i) {
        CHECK_FALSE(name(static_cast<Biome>(i)).empty());
        CHECK(name(static_cast<Biome>(i)) != "unknown");
    }
}
