#include <ws/surface/patch_source.hpp>

#include <ws/core/log.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/spatial/units.hpp>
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

Result<mesh::Solid> PatchSource::ground(spatial::CellKey key) {
    const spatial::OctreeFrame& frame = store_->planet().frame;
    if (!frame.accepts(key)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{} is finer than the planet's leaves", key.to_string()));
    }
    auto stored = store_->get_patch(key);
    if (!stored) {
        return std::unexpected{std::move(stored.error())};
    }
    if (*stored && (*stored)->recipe == settings_.recipe) {
        auto mesh = decode_patch((*stored)->data, decompressor_);
        if (!mesh) {
            return make_error(ErrorCode::Corrupt,
                              std::format("stored patch {} cannot be read: {}", key.to_string(),
                                          mesh.error().describe()));
        }
        auto solid = mesh::Solid::from_mesh(*mesh);
        if (!solid) {
            return make_error(ErrorCode::Corrupt,
                              std::format("stored patch {} is no solid: {}", key.to_string(),
                                          solid.error().describe()));
        }
        ++counters_.read;
        return solid;
    }
    if (*stored) {
        ++counters_.stale;
    }

    const spatial::WorldBox cell = frame.bounds(key);
    const auto low = spatial::relative_metres(cell.min, frame.centre());
    const auto high = spatial::relative_metres(cell.max, frame.centre());
    if (!low || !high) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("{} lies too far from the planet's centre", key.to_string()));
    }
    auto solid =
        ground_in_box(field_, lattice_, model::Box{.min = *low, .max = *high}, settings_.cap);
    if (!solid) {
        return make_error(solid.error().code, std::format("building patch {}: {}", key.to_string(),
                                                          solid.error().message));
    }
    auto data = encode_patch(solid->mesh(), compressor_);
    if (!data) {
        return std::unexpected{std::move(data.error())};
    }
    const std::size_t bytes = data->size();
    if (auto put = store_->put_patch(
            {.key = key, .recipe = settings_.recipe, .edit_sequence = 0, .data = std::move(*data)});
        !put) {
        return std::unexpected{std::move(put.error())};
    }
    ++counters_.built;
    log::debug(channel(), "patch {} built: {} triangles, {} bytes", key.to_string(),
               solid->triangle_count(), bytes);
    return solid;
}

} // namespace ws::surface
