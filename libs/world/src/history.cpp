#include <ws/world/history.hpp>

#include <ws/core/log.hpp>
#include <ws/model/chunk.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/model/operation_codec.hpp>
#include <ws/spatial/units.hpp>

#include <algorithm>
#include <cmath>
#include <format>

namespace ws::world {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("world.history");
    return id;
}

// Distances this many sample spacings from the surface or farther are stored saturated.
constexpr double saturation_spacings =
    static_cast<double>(terrain::distance_max) / terrain::distance_steps_per_spacing;

// The world box covering `box`, rounded outwards and clipped to the planet's octree; a box
// reaching everywhere covers the whole octree.
spatial::WorldBox to_world(const spatial::OctreeFrame& frame, const model::Box& box) {
    const spatial::WorldBox root = frame.root_box();
    const spatial::WorldPos centre = frame.centre();
    const auto clamp = [](double metres, std::int64_t origin, std::int64_t lo, std::int64_t hi,
                          bool up) {
        const double units = (up ? std::ceil(metres * spatial::units_per_metre)
                                 : std::floor(metres * spatial::units_per_metre));
        const double absolute = units + static_cast<double>(origin);
        if (!(absolute > static_cast<double>(lo))) {
            return lo;
        }
        if (!(absolute < static_cast<double>(hi))) {
            return hi;
        }
        return static_cast<std::int64_t>(absolute);
    };
    return spatial::WorldBox{
        .min = {.x = clamp(box.min.x, centre.x, root.min.x, root.max.x, false),
                .y = clamp(box.min.y, centre.y, root.min.y, root.max.y, false),
                .z = clamp(box.min.z, centre.z, root.min.z, root.max.z, false)},
        .max = {.x = clamp(box.max.x, centre.x, root.min.x, root.max.x, true),
                .y = clamp(box.max.y, centre.y, root.min.y, root.max.y, true),
                .z = clamp(box.max.z, centre.z, root.min.z, root.max.z, true)},
    };
}

// The store keeps edits with non-empty bounds; a point-like or flat influence gets one unit.
spatial::WorldBox non_empty(spatial::WorldBox b) {
    const auto widen = [](std::int64_t& lo, std::int64_t& hi) {
        if (hi <= lo) {
            hi = lo + 1;
        }
    };
    widen(b.min.x, b.max.x);
    widen(b.min.y, b.max.y);
    widen(b.min.z, b.max.z);
    return b;
}

struct Decoded {
    std::vector<model::Operation> operations;
    std::vector<std::uint64_t> sequences;
};

Result<Decoded> decode_all(const std::vector<terrain_store::EditRecord>& records) {
    Decoded out;
    out.operations.reserve(records.size());
    out.sequences.reserve(records.size());
    for (const terrain_store::EditRecord& r : records) {
        auto op = model::decode(r.kind, r.payload);
        if (!op) {
            return make_error(op.error().code,
                              std::format("edit {}: {}", r.sequence, op.error().message));
        }
        out.operations.push_back(*op);
        out.sequences.push_back(r.sequence);
    }
    return out;
}

} // namespace

Result<terrain_store::EditRequest> edit_for(const spatial::OctreeFrame& frame,
                                            const model::Operation& op, std::uint64_t author) {
    auto encoded = model::encode(op);
    if (!encoded) {
        return std::unexpected{std::move(encoded.error())};
    }
    return terrain_store::EditRequest{
        .author = author,
        .kind = static_cast<std::uint16_t>(encoded->kind),
        .bounds = non_empty(to_world(frame, model::influence(op))),
        .payload = std::move(encoded->payload),
    };
}

Result<std::uint64_t> record(terrain_store::TerrainStore& store, const model::Operation& op,
                             std::uint64_t author) {
    auto edit = edit_for(store.planet().frame, op, author);
    if (!edit) {
        return std::unexpected{std::move(edit.error())};
    }
    return store.append_edit(*edit);
}

// Widens the search until the operations kept for the chunk cannot reach past it: anything
// beyond would have to lie farther away than everything kept after it can move surfaces, which
// is exactly what relevant_operations() leaves out.
Result<ChunkHistory> chunk_history(terrain_store::TerrainStore& store, spatial::CellKey key) {
    const auto frame = model::chunk_frame(store.layout(), key);
    if (!frame) {
        return std::unexpected{frame.error()};
    }
    const double saturation = saturation_spacings * frame->spacing;
    double margin = saturation;
    for (int round = 0;; ++round) {
        const spatial::WorldBox region =
            non_empty(to_world(store.planet().frame, frame->samples.expanded(margin)));
        auto records = store.edits_overlapping(region, 0);
        if (!records) {
            return std::unexpected{std::move(records.error())};
        }
        auto decoded = decode_all(*records);
        if (!decoded) {
            return std::unexpected{std::move(decoded.error())};
        }
        const std::vector<bool> kept = model::relevant_mask(decoded->operations, *frame);
        double reach = 0.0;
        ChunkHistory history;
        for (std::size_t i = 0; i < kept.size(); ++i) {
            if (kept[i]) {
                reach += model::reach_within(decoded->operations[i], frame->samples);
                history.operations.push_back(decoded->operations[i]);
                history.newest = std::max(history.newest, decoded->sequences[i]);
            }
        }
        if (saturation + reach <= margin) {
            log::trace(channel(), "{}: {} of {} operations after {} rounds", key.to_string(),
                       history.operations.size(), records->size(), round + 1);
            return history;
        }
        margin = saturation + reach;
    }
}

Result<terrain::Chunk> materialize(terrain_store::TerrainStore& store, spatial::CellKey key) {
    const auto frame = model::chunk_frame(store.layout(), key);
    if (!frame) {
        return std::unexpected{frame.error()};
    }
    auto stored = store.get_chunk(key);
    if (!stored) {
        return std::unexpected{std::move(stored.error())};
    }
    if (stored->has_value() && (*stored)->stamp.generator == model::sampler_version) {
        // Of the operations recorded since, the newest one kept would have to act within
        // saturation of the chunk, as nothing kept after it could carry it farther.
        const spatial::WorldBox near = non_empty(to_world(
            store.planet().frame, frame->samples.expanded(saturation_spacings * frame->spacing)));
        auto newer = store.edits_overlapping(near, (*stored)->stamp.edit_sequence);
        if (!newer) {
            return std::unexpected{std::move(newer.error())};
        }
        if (newer->empty()) {
            return std::move(**stored);
        }
    }
    // Read first: an operation recorded while sampling is then newer than the stamp.
    auto latest = store.latest_edit_sequence();
    if (!latest) {
        return std::unexpected{std::move(latest.error())};
    }
    auto history = chunk_history(store, key);
    if (!history) {
        return std::unexpected{std::move(history.error())};
    }
    auto samples = model::sample_chunk(store.layout(), key, history->operations);
    if (!samples) {
        return std::unexpected{std::move(samples.error())};
    }
    terrain::Chunk chunk{.key = key,
                         .stamp = {.generator = model::sampler_version, .edit_sequence = *latest},
                         .samples = std::move(*samples)};
    if (auto put = store.put_chunk(chunk); !put) {
        return std::unexpected{std::move(put.error())};
    }
    return chunk;
}

} // namespace ws::world
