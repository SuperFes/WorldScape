#pragma once

#include <ws/climate/settings.hpp>
#include <ws/core/result.hpp>
#include <ws/model/operation.hpp>
#include <ws/tectonics/settings.hpp>
#include <ws/terrain/sample.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/world/materials.hpp>
#include <ws/world/rivers.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ws::world {

// Operations recorded by world generation carry this author.
inline constexpr std::uint64_t generation_author = 0;

// Bumped whenever the same settings would generate different operations.
inline constexpr std::uint32_t generator_version = 23;

// What a planet is generated from, besides the seed and leaf size its store already holds. Sizes
// of features follow from the radius; heights from the relief, the metres a tall mountain rises.
struct GenerationSettings {
    double radius_m = 0.0;
    double relief_m = 0.0;
    // The simulation shaping continents and oceans; its seed is ignored and derived from the
    // planet's.
    tectonics::Settings tectonics;
    // Height of the sea above the radius: ground below it is sea floor.
    double sea_level_m = 0.0;
    // How deep the ground each biome leaves lies over the bedrock.
    double soil_depth_m = 2.0;
    // The climate worked out over the sculpted landforms, deciding each region's biome.
    climate::Settings climate;
    // Rivers drained from that climate's rain, cutting their valleys.
    RiverSettings rivers;

    friend bool operator==(const GenerationSettings&, const GenerationSettings&) = default;
};

// One line for logs and reports.
[[nodiscard]] std::string describe(const GenerationSettings& settings);

// InvalidArgument unless the radius and relief are finite and positive, with the relief below the
// radius, the sea level within twice the relief of the radius, the soil depth finite and not
// negative, and the tectonic, climate and river settings valid.
[[nodiscard]] Status validate(const GenerationSettings& settings);

// The planet's first form: plate tectonics run on the planet's seed, its relief sculpted as
// uplifts on a sphere of bedrock, and displacement adding detail from hills down to the leaf
// size; then the climate read off that ground, the valleys its rivers cut, its biomes coating
// the surface and the rivers' beds.
// InvalidArgument for settings that fail validate().
// The detail a planet's store holds: the leaf size, its finest, and the sample spacing of its
// coarsest chunks.
struct StoredDetail {
    double leaf_size_m = 0.0;
    double coarsest_spacing_m = 0.0;
};

[[nodiscard]] Result<std::vector<model::Operation>>
planet_operations(std::uint64_t seed, const GenerationSettings& settings,
                  const StoredDetail& detail);

// The record kept beside the history saying a planet was generated, and from what.
[[nodiscard]] std::vector<std::byte> encode_generation(const GenerationSettings& settings);
// Unsupported for a record from another generator version, Parse or Corrupt for a damaged one.
[[nodiscard]] Result<GenerationSettings> decode_generation(std::span<const std::byte> data);

struct Generated {
    // False when the store already held a planet generated from the same settings.
    bool created = false;
    std::size_t operations = 0;
};

// The sequence of the last operation generation recorded: generation records every operation
// together in an empty log, so edits made afterwards follow it. NotFound for a store never
// generated.
[[nodiscard]] Result<std::uint64_t> generated_through(terrain_store::TerrainStore& store);

// The settings the planet in `store` was generated from, as recorded. NotFound for a store never
// generated.
[[nodiscard]] Result<std::vector<std::byte>> generation_record(terrain_store::TerrainStore& store);

// Generates the planet into an empty store, recording its operations and the generation record
// together. A store generated before is left as it is when the settings match, and refused
// with InvalidArgument when they do not; a store whose history was started some other way is
// refused with Corrupt.
[[nodiscard]] Result<Generated> generate(terrain_store::TerrainStore& store,
                                         const GenerationSettings& settings);

} // namespace ws::world
