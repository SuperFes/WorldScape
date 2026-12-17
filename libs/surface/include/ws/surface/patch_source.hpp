#pragma once

#include <ws/core/result.hpp>
#include <ws/geodesic/lattice.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/surface/patch.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/zstd/zstd.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::surface {

// Changed whenever patches built from the same inputs would come out differently.
inline constexpr std::uint32_t patch_builder_version = 4;

// Names everything a patch is built from: the generation that made the operations, as its record
// encodes it, the lattice level and the builder.
[[nodiscard]] std::uint64_t patch_recipe(std::span<const std::byte> generation,
                                         int lattice_level) noexcept;

// The planet's ground cell by cell: read from the store when built before from the same recipe,
// otherwise built from the generated operations; then every edit recorded since that reaches the
// cell is applied, and the result stored for next time. One per thread: it keeps compression
// contexts of its own, though stores may be shared.
class PatchSource {
public:
    struct Settings {
        std::uint64_t recipe = 0;
        // The edit log's last generated operation: what follows it is edited onto the patches.
        std::uint64_t generated_through = 0;
        // Edited shapes' facets are no longer than about this, in metres.
        double edit_edge = 0.5;
    };
    struct Counters {
        std::size_t read = 0;
        std::size_t built = 0;
        // Stored from another recipe and built again.
        std::size_t stale = 0;
        // Edits applied.
        std::size_t edits = 0;

        Counters& operator+=(const Counters& other) noexcept {
            read += other.read;
            built += other.built;
            stale += other.stale;
            edits += other.edits;
            return *this;
        }
    };

    // `field` is the generated operations made ready over every direction, from the centre to
    // above the highest ground: edits reach into the planet, where the ground beneath them is
    // read from it. It is copied, sharing what it has prepared.
    [[nodiscard]] static Result<PatchSource> create(terrain_store::TerrainStore& store,
                                                    const model::Evaluator& field,
                                                    const geodesic::Lattice& lattice,
                                                    const Settings& settings);

    // The ground inside the cell as generated, with every edit since applied by apply_shape().
    // Edits other than shapes added or carved are refused, as is the cell they reach.
    [[nodiscard]] Result<Patch> ground(spatial::CellKey key);
    // A source over the same store, operations, lattice and settings for another thread, with
    // compression contexts and counters of its own.
    [[nodiscard]] Result<PatchSource> another() const;
    [[nodiscard]] const Counters& counters() const noexcept { return counters_; }
    [[nodiscard]] const Settings& settings() const noexcept { return settings_; }

private:
    PatchSource(terrain_store::TerrainStore& store, model::Evaluator field,
                const geodesic::Lattice& lattice, const Settings& settings,
                zstd::Compressor compressor, zstd::Decompressor decompressor);

    // Applies the edits after `after`, up to `through`, that reach the cell; whether any did.
    [[nodiscard]] Result<bool> edit(spatial::CellKey key, const spatial::WorldBox& cell,
                                    const model::Box& box, Patch& patch, std::uint64_t after,
                                    std::uint64_t through);

    terrain_store::TerrainStore* store_;
    model::Evaluator field_;
    geodesic::Lattice lattice_;
    Settings settings_;
    zstd::Compressor compressor_;
    zstd::Decompressor decompressor_;
    Counters counters_;
};

} // namespace ws::surface
