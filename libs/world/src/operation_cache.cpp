#include <ws/world/operation_cache.hpp>

#include <ws/core/assert.hpp>
#include <ws/model/operation_codec.hpp>

#include <format>
#include <optional>
#include <utility>

namespace ws::world {

OperationCache::OperationCache(std::size_t budget_bytes) : budget_bytes_{budget_bytes} {}

Result<std::vector<model::Operation>>
OperationCache::operations(terrain_store::TerrainStore& store,
                           std::span<const terrain_store::EditHeader> headers) {
    std::vector<std::optional<model::Operation>> found(headers.size());
    {
        const std::scoped_lock lock{mutex_};
        for (std::size_t i = 0; i < headers.size(); ++i) {
            const auto at = by_sequence_.find(headers[i].sequence);
            if (at != by_sequence_.end()) {
                found[i] = at->second->operation;
                touch(at->second);
                ++hits_;
            }
        }
    }
    // Decoded outside the lock; a thread racing to decode the same edit keeps an equal copy.
    std::vector<Entry> decoded;
    for (std::size_t i = 0; i < headers.size(); ++i) {
        if (found[i]) {
            continue;
        }
        auto record = store.get_edit(headers[i].sequence);
        if (!record) {
            return std::unexpected{std::move(record.error())};
        }
        if (!record->has_value()) {
            return make_error(ErrorCode::Corrupt,
                              std::format("edit {} is indexed but missing", headers[i].sequence));
        }
        auto op = model::decode((*record)->kind, (*record)->payload);
        if (!op) {
            return make_error(op.error().code,
                              std::format("edit {}: {}", headers[i].sequence, op.error().message));
        }
        found[i] = *op;
        decoded.push_back(Entry{.sequence = headers[i].sequence,
                                .operation = std::move(*op),
                                .bytes = (*record)->payload.size()});
    }
    if (!decoded.empty()) {
        const std::scoped_lock lock{mutex_};
        misses_ += decoded.size();
        for (Entry& entry : decoded) {
            insert(std::move(entry));
        }
    }
    std::vector<model::Operation> out;
    out.reserve(found.size());
    for (auto& op : found) {
        if (op) {
            out.push_back(std::move(*op));
        }
    }
    WS_ASSERT(out.size() == headers.size(), "every edit header resolved to an operation");
    return out;
}

OperationCache::Stats OperationCache::stats() const {
    const std::scoped_lock lock{mutex_};
    return Stats{.hits = hits_, .misses = misses_, .entries = entries_.size(), .bytes = bytes_};
}

void OperationCache::touch(std::list<Entry>::iterator entry) {
    entries_.splice(entries_.begin(), entries_, entry);
}

void OperationCache::insert(Entry entry) {
    if (const auto at = by_sequence_.find(entry.sequence); at != by_sequence_.end()) {
        touch(at->second);
        return;
    }
    bytes_ += entry.bytes;
    const std::uint64_t sequence = entry.sequence;
    entries_.push_front(std::move(entry));
    by_sequence_.emplace(sequence, entries_.begin());
    // The newest entry stays even alone over budget: it is about to be used.
    while (bytes_ > budget_bytes_ && entries_.size() > 1) {
        const Entry& oldest = entries_.back();
        bytes_ -= oldest.bytes;
        by_sequence_.erase(oldest.sequence);
        entries_.pop_back();
    }
}

} // namespace ws::world
