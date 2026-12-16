#include <ws/surface/patch_source.hpp>

#include <ws/core/log.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/model/operation_codec.hpp>
#include <ws/spatial/units.hpp>
#include <ws/surface/edit.hpp>
#include <ws/surface/patch.hpp>
#include <ws/surface/patch_codec.hpp>

#include <format>
#include <utility>

namespace ws::surface {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("surface.patches");
    return id;
}

} // namespace

std::uint64_t patch_recipe(std::span<const std::byte> generation, int lattice_level) noexcept {
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (const std::byte b : generation) {
        h = (h ^ std::to_integer<std::uint8_t>(b)) * 0x100000001b3ULL;
    }
    return dmath::hash(h, patch_builder_version, lattice_level);
}

Result<PatchSource> PatchSource::create(terrain_store::TerrainStore& store,
                                        const model::Evaluator& field,
                                        const geodesic::Lattice& lattice,
                                        const Settings& settings) {
    auto compressor = zstd::Compressor::create();
    if (!compressor) {
        return std::unexpected{std::move(compressor.error())};
    }
    auto decompressor = zstd::Decompressor::create();
    if (!decompressor) {
        return std::unexpected{std::move(decompressor.error())};
    }
    return PatchSource{
        store, field, lattice, settings, std::move(*compressor), std::move(*decompressor)};
}

PatchSource::PatchSource(terrain_store::TerrainStore& store, model::Evaluator field,
                         const geodesic::Lattice& lattice, const Settings& settings,
                         zstd::Compressor compressor, zstd::Decompressor decompressor)
    : store_(&store), field_(std::move(field)), lattice_(lattice), settings_(settings),
      compressor_(std::move(compressor)), decompressor_(std::move(decompressor)) {}

Result<PatchSource> PatchSource::another() const {
    return create(*store_, field_, lattice_, settings_);
}

Result<mesh::Solid> PatchSource::ground(spatial::CellKey key) {
    const spatial::OctreeFrame& frame = store_->planet().frame;
    if (!frame.accepts(key)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{} is finer than the planet's leaves", key.to_string()));
    }
    // Read first, so an edit recorded meanwhile is left for next time rather than half seen.
    auto latest = store_->latest_edit_sequence();
    if (!latest) {
        return std::unexpected{std::move(latest.error())};
    }
    const spatial::WorldBox cell = frame.bounds(key);
    const auto low = spatial::relative_metres(cell.min, frame.centre());
    const auto high = spatial::relative_metres(cell.max, frame.centre());
    if (!low || !high) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("{} lies too far from the planet's centre", key.to_string()));
    }
    const model::Box box{.min = *low, .max = *high};

    auto stored = store_->get_patch(key);
    if (!stored) {
        return std::unexpected{std::move(stored.error())};
    }
    std::optional<mesh::Solid> patch;
    std::uint64_t stamp = settings_.generated_through;
    bool changed = false;
    if (*stored && (*stored)->recipe == settings_.recipe) {
        auto mesh = decode_patch((*stored)->data, decompressor_);
        if (!mesh) {
            return make_error(ErrorCode::Corrupt,
                              std::format("stored patch {} cannot be read: {}", key.to_string(),
                                          mesh.error().describe()));
        }
        // Cells wholly above the ground keep nothing.
        auto solid = mesh->triangles.empty() ? Result<mesh::Solid>{mesh::Solid{}}
                                             : mesh::Solid::from_mesh(*mesh);
        if (!solid) {
            return make_error(ErrorCode::Corrupt,
                              std::format("stored patch {} is no solid: {}", key.to_string(),
                                          solid.error().describe()));
        }
        ++counters_.read;
        patch = std::move(*solid);
        stamp = (*stored)->edit_sequence;
    } else {
        if (*stored) {
            ++counters_.stale;
        }
        auto solid = ground_in_box(field_, lattice_, box, settings_.cap);
        if (!solid) {
            return make_error(
                solid.error().code,
                std::format("building patch {}: {}", key.to_string(), solid.error().message));
        }
        ++counters_.built;
        patch = std::move(*solid);
        changed = true;
    }

    if (stamp < *latest) {
        auto edited = edit(key, cell, box, *patch, stamp, *latest);
        if (!edited) {
            return std::unexpected{std::move(edited.error())};
        }
        changed = changed || *edited;
        stamp = *latest;
    }
    if (!changed) {
        return std::move(*patch);
    }
    auto data = encode_patch(patch->mesh(), compressor_);
    if (!data) {
        return std::unexpected{std::move(data.error())};
    }
    const std::size_t bytes = data->size();
    if (auto put = store_->put_patch({.key = key,
                                      .recipe = settings_.recipe,
                                      .edit_sequence = stamp,
                                      .data = std::move(*data)});
        !put) {
        return std::unexpected{std::move(put.error())};
    }
    log::debug(channel(), "patch {} stored through edit {}: {} triangles, {} bytes",
               key.to_string(), stamp, patch->triangle_count(), bytes);
    return std::move(*patch);
}

Result<bool> PatchSource::edit(spatial::CellKey key, const spatial::WorldBox& cell,
                               const model::Box& box, mesh::Solid& patch, std::uint64_t after,
                               std::uint64_t through) {
    // Every edit since generation that reaches the cell: those already applied still say what the
    // ground behind a new carving is made of.
    auto records = store_->edits_overlapping(cell, settings_.generated_through);
    if (!records) {
        return std::unexpected{std::move(records.error())};
    }
    std::vector<model::ShapeOp> shapes;
    std::vector<std::uint64_t> sequences;
    for (const terrain_store::EditRecord& r : *records) {
        if (r.sequence > through) {
            break;
        }
        auto op = model::decode(r.kind, r.payload);
        if (!op) {
            return make_error(ErrorCode::Corrupt,
                              std::format("edit {} reaching {} cannot be read: {}", r.sequence,
                                          key.to_string(), op.error().describe()));
        }
        const auto* shape = std::get_if<model::ShapeOp>(&*op);
        if (shape == nullptr) {
            return make_error(ErrorCode::Unsupported,
                              std::format("edit {} reaching {} is no shape added or carved, which "
                                          "is all a patch can be edited by",
                                          r.sequence, key.to_string()));
        }
        shapes.push_back(*shape);
        sequences.push_back(r.sequence);
    }
    bool applied = false;
    for (std::size_t n = 0; n < shapes.size(); ++n) {
        if (sequences[n] <= after) {
            continue;
        }
        // What lies inside the solid: the newest earlier shape added there, or the ground as
        // generated.
        const MaterialInside inside = [&](const dmath::Vec3& p) {
            for (std::size_t k = n; k-- > 0;) {
                if (shapes[k].combine == model::Combine::Add &&
                    model::distance(shapes[k].shape, p) <= settings_.edit_edge) {
                    return shapes[k].material;
                }
            }
            return field_(p).material;
        };
        auto next = apply_shape(patch, shapes[n], box, settings_.edit_edge, settings_.cap, inside);
        if (!next) {
            return make_error(next.error().code,
                              std::format("applying edit {} to {}: {}", sequences[n],
                                          key.to_string(), next.error().message));
        }
        patch = std::move(*next);
        applied = true;
        ++counters_.edits;
    }
    return applied;
}

} // namespace ws::surface
