#pragma once

#include <ws/core/result.hpp>
#include <ws/model/operation.hpp>
#include <ws/terrain_store/terrain_store.hpp>

#include <cstddef>
#include <cstdint>
#include <list>
#include <mutex>
#include <span>
#include <unordered_map>
#include <vector>

namespace ws::world {

// Operations decoded from a planet's history, by sequence. A recorded operation never changes, so
// one decoded copy serves every chunk and every thread; past a budget of encoded bytes the least
// recently used are dropped. Safe to share between threads.
class OperationCache {
public:
    static constexpr std::size_t default_budget_bytes = std::size_t{64} << 20U;

    struct Stats {
        std::uint64_t hits = 0;
        std::uint64_t misses = 0;
        std::size_t entries = 0;
        std::size_t bytes = 0;
    };

    explicit OperationCache(std::size_t budget_bytes = default_budget_bytes);

    // The operations `headers` name, in their order, read from `store` where not cached.
    [[nodiscard]] Result<std::vector<model::Operation>>
    operations(terrain_store::TerrainStore& store,
               std::span<const terrain_store::EditHeader> headers);

    [[nodiscard]] Stats stats() const;

private:
    struct Entry {
        std::uint64_t sequence = 0;
        model::Operation operation;
        std::size_t bytes = 0;
    };

    // Moves the entry to the front as the most recently used.
    void touch(std::list<Entry>::iterator entry);
    void insert(Entry entry);

    std::size_t budget_bytes_;
    mutable std::mutex mutex_;
    // Most recently used first.
    std::list<Entry> entries_;
    std::unordered_map<std::uint64_t, std::list<Entry>::iterator> by_sequence_;
    std::size_t bytes_ = 0;
    std::uint64_t hits_ = 0;
    std::uint64_t misses_ = 0;
};

} // namespace ws::world
