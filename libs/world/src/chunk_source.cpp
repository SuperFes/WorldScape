#include <ws/world/chunk_source.hpp>

#include <ws/world/history.hpp>

#include <algorithm>
#include <utility>

namespace ws::world {

ChunkSource::ChunkSource(terrain_store::TerrainStore& store, OperationCache& operations,
                         std::size_t capacity)
    : store_{store}, operations_{operations}, capacity_{std::max<std::size_t>(capacity, 1)} {}

Result<std::shared_ptr<const terrain::Chunk>> ChunkSource::get(spatial::CellKey key) {
    const U128 bits = key.bits();
    {
        std::unique_lock lock{mutex_};
        while (true) {
            const auto at = slots_.find(bits);
            if (at == slots_.end()) {
                slots_.emplace(bits, Slot{});
                break;
            }
            if (!at->second.loading) {
                recency_.splice(recency_.begin(), recency_, at->second.recency);
                return at->second.chunk;
            }
            // Another thread is materializing it; if that fails the slot goes and this one tries.
            ++stats_.waits;
            loaded_.wait(lock);
        }
    }
    auto chunk = [&]() -> Result<terrain::Chunk> {
        auto connection = take_connection();
        if (!connection) {
            return std::unexpected{std::move(connection.error())};
        }
        if (!*connection) {
            return materialize(store_, operations_, key);
        }
        auto made = materialize(**connection, operations_, key);
        give_back(std::move(*connection));
        return made;
    }();
    const std::scoped_lock lock{mutex_};
    const auto at = slots_.find(bits);
    if (!chunk) {
        slots_.erase(at);
        loaded_.notify_all();
        return std::unexpected{std::move(chunk.error())};
    }
    auto shared = std::make_shared<const terrain::Chunk>(std::move(*chunk));
    at->second.loading = false;
    at->second.chunk = shared;
    recency_.push_front(bits);
    at->second.recency = recency_.begin();
    ++stats_.loads;
    evict();
    loaded_.notify_all();
    return shared;
}

ChunkSource::Stats ChunkSource::stats() const {
    const std::scoped_lock lock{mutex_};
    return stats_;
}

Result<std::unique_ptr<terrain_store::TerrainStore>> ChunkSource::take_connection() {
    {
        const std::scoped_lock lock{mutex_};
        if (only_connection_) {
            return nullptr;
        }
        if (!idle_.empty()) {
            auto connection = std::move(idle_.back());
            idle_.pop_back();
            return connection;
        }
    }
    auto opened = store_.connect();
    if (!opened) {
        if (opened.error().code != ErrorCode::Unsupported) {
            return std::unexpected{std::move(opened.error())};
        }
        const std::scoped_lock lock{mutex_};
        only_connection_ = true;
        return nullptr;
    }
    return std::make_unique<terrain_store::TerrainStore>(std::move(*opened));
}

void ChunkSource::give_back(std::unique_ptr<terrain_store::TerrainStore> connection) {
    const std::scoped_lock lock{mutex_};
    idle_.push_back(std::move(connection));
}

void ChunkSource::evict() {
    while (recency_.size() > capacity_) {
        slots_.erase(recency_.back());
        recency_.pop_back();
    }
}

} // namespace ws::world
