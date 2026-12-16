#pragma once

#include <ws/core/result.hpp>
#include <ws/geodesic/lattice.hpp>
#include <ws/mesh/solid.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/zstd/zstd.hpp>

#include <cstddef>
#include <cstdint>
#include <span>

namespace ws::surface {

// Changed whenever patches built from the same inputs would come out differently.
inline constexpr std::uint32_t patch_builder_version = 1;

// Names everything a patch is built from: the generation that made the operations, as its record
// encodes it, the lattice level and the builder.
[[nodiscard]] std::uint64_t patch_recipe(std::span<const std::byte> generation,
                                         int lattice_level) noexcept;

// The planet's ground cell by cell: read from the store when built before from the same recipe,
// otherwise built from the operations and stored for next time. One per thread: it keeps
// compression contexts of its own, though stores may be shared.
class PatchSource {
public:
    struct Settings {
        std::uint64_t recipe = 0;
        // Faces where cells meet.
        mesh::MaterialId cap = 0;
    };
    struct Counters {
        std::size_t read = 0;
        std::size_t built = 0;
        // Stored from another recipe and built again.
        std::size_t stale = 0;
    };

    // `field` must be made ready over the whole planet's ground, and outlive nothing: it is
    // copied, sharing what it has prepared.
    [[nodiscard]] static Result<PatchSource> create(terrain_store::TerrainStore& store,
                                                    const model::Evaluator& field,
                                                    const geodesic::Lattice& lattice,
                                                    const Settings& settings);

    // The ground inside the cell, as ground_in_box() gives it.
    [[nodiscard]] Result<mesh::Solid> ground(spatial::CellKey key);
    [[nodiscard]] const Counters& counters() const noexcept { return counters_; }

private:
    PatchSource(terrain_store::TerrainStore& store, model::Evaluator field,
                const geodesic::Lattice& lattice, const Settings& settings,
                zstd::Compressor compressor, zstd::Decompressor decompressor);

    terrain_store::TerrainStore* store_;
    model::Evaluator field_;
    geodesic::Lattice lattice_;
    Settings settings_;
    zstd::Compressor compressor_;
    zstd::Decompressor decompressor_;
    Counters counters_;
};

} // namespace ws::surface
