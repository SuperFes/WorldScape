#pragma once

#include <ws/core/result.hpp>
#include <ws/core/u128.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/terrain/chunk.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/world/operation_cache.hpp>

#include <condition_variable>
#include <cstddef>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <vector>

namespace ws::world {

// Chunks as a planet's history makes them, for any number of threads at once: each is
// materialized once however many ask for it together, and the most recently used are kept.
// Threads materialize through connections of their own to the store's file, so they read it side
// by side; a store in memory has one connection, which they then share. The store and cache must
// outlive the source.
class ChunkSource {
public:
    ChunkSource(terrain_store::TerrainStore& store, OperationCache& operations,
                std::size_t capacity);

    [[nodiscard]] Result<std::shared_ptr<const terrain::Chunk>> get(spatial::CellKey key);

    struct Stats {
        // Chunks materialized: read from the store or sampled again.
        std::size_t loads = 0;
        // Requests that waited for another thread materializing the same chunk.
        std::size_t waits = 0;
    };

    [[nodiscard]] Stats stats() const;

private:
    struct Slot {
        bool loading = true;
        std::shared_ptr<const terrain::Chunk> chunk;
        // Where the slot sits among the loaded, most recently used first.
        std::list<U128>::iterator recency;
    };

    void evict();
    // A connection no other thread is using, idle or newly opened; null when the store can have
    // no other connection, and is used itself.
    Result<std::unique_ptr<terrain_store::TerrainStore>> take_connection();
    void give_back(std::unique_ptr<terrain_store::TerrainStore> connection);

    terrain_store::TerrainStore& store_;
    OperationCache& operations_;
    std::size_t capacity_;
    mutable std::mutex mutex_;
    std::condition_variable loaded_;
    std::map<U128, Slot> slots_;
    std::list<U128> recency_;
    std::vector<std::unique_ptr<terrain_store::TerrainStore>> idle_;
    bool only_connection_ = false;
    Stats stats_;
};

} // namespace ws::world
