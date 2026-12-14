#pragma once

#include <ws/core/result.hpp>
#include <ws/model/operation.hpp>
#include <ws/tectonics/settings.hpp>
#include <ws/terrain/sample.hpp>
#include <ws/terrain_store/terrain_store.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace ws::world {

// Operations recorded by world generation carry this author.
inline constexpr std::uint64_t generation_author = 0;

// Materials generation lays down.
inline constexpr terrain::MaterialId bedrock = 1;

// Bumped whenever the same settings would generate different operations.
inline constexpr std::uint32_t generator_version = 2;

// What a planet is generated from, besides the seed and leaf size its store already holds. Sizes
// of features follow from the radius; heights from the relief, the metres a tall mountain rises.
struct GenerationSettings {
    double radius_m = 0.0;
    double relief_m = 0.0;
    // The simulation shaping continents and oceans; its seed is ignored and derived from the
    // planet's.
    tectonics::Settings tectonics;

    friend bool operator==(const GenerationSettings&, const GenerationSettings&) = default;
};

// One line for logs and reports.
[[nodiscard]] std::string describe(const GenerationSettings& settings);

// InvalidArgument unless the radius and relief are finite and positive, with the relief below the
// radius, and the tectonic settings are valid.
[[nodiscard]] Status validate(const GenerationSettings& settings);

// The planet's first form: plate tectonics run on the planet's seed, its relief sculpted as
// uplifts on a sphere of bedrock, and displacement adding detail from hills down to the leaf
// size. InvalidArgument for settings that fail validate().
[[nodiscard]] Result<std::vector<model::Operation>>
planet_operations(std::uint64_t seed, const GenerationSettings& settings, double leaf_size_m);

// The record kept beside the history saying a planet was generated, and from what.
[[nodiscard]] std::vector<std::byte> encode_generation(const GenerationSettings& settings);
// Unsupported for a record from another generator version, Parse or Corrupt for a damaged one.
[[nodiscard]] Result<GenerationSettings> decode_generation(std::span<const std::byte> data);

struct Generated {
    // False when the store already held a planet generated from the same settings.
    bool created = false;
    std::size_t operations = 0;
};

// Generates the planet into an empty store, recording its operations and the generation record
// together. A store generated before is left as it is when the settings match, and refused
// with InvalidArgument when they do not; a store whose history was started some other way is
// refused with Corrupt.
[[nodiscard]] Result<Generated> generate(terrain_store::TerrainStore& store,
                                         const GenerationSettings& settings);

} // namespace ws::world
