#pragma once

#include <ws/core/result.hpp>
#include <ws/model/operation.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/terrain/chunk.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/world/operation_cache.hpp>

#include <cstdint>
#include <vector>

namespace ws::world {

// The planet is what its history of modelling operations makes of empty space. The history is
// the store's edit log: generation and editing both append to it, and chunks are its evaluated
// result, kept in the store and sampled again when an operation that reaches them is added.

// The edit that records `op`, by `author`: its encoding, bounded by everything it can change.
[[nodiscard]] Result<terrain_store::EditRequest>
edit_for(const spatial::OctreeFrame& frame, const model::Operation& op, std::uint64_t author);

// Appends `op`, by `author`, to the planet's history; returns its sequence.
[[nodiscard]] Result<std::uint64_t> record(terrain_store::TerrainStore& store,
                                           const model::Operation& op, std::uint64_t author);

// The operations of the history that can change a chunk's samples, in history order, and the
// sequence of the newest of them (zero when there are none).
struct ChunkHistory {
    std::vector<model::Operation> operations;
    std::uint64_t newest = 0;
};

// Operations are decoded through `cache`, which must hold this store's history alone.
[[nodiscard]] Result<ChunkHistory> chunk_history(terrain_store::TerrainStore& store,
                                                 OperationCache& cache, spatial::CellKey key);

// The chunk as the history makes it now: the stored copy while no operation recorded since it was
// sampled reaches it, otherwise sampled again and stored, stamped with the latest sequence of the
// history it was sampled from.
[[nodiscard]] Result<terrain::Chunk> materialize(terrain_store::TerrainStore& store,
                                                 OperationCache& cache, spatial::CellKey key);

} // namespace ws::world
