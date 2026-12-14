#include <ws/terrain/chunk_layout.hpp>

#include <ws/core/assert.hpp>
#include <ws/terrain/chunk.hpp>

#include <format>

namespace ws::terrain {

Result<ChunkLayout> ChunkLayout::create(const spatial::OctreeFrame& frame) {
    if (frame.leaf_depth() < chunk_log2) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("leaf depth {} is shallower than one chunk ({} levels)",
                                      frame.leaf_depth(), chunk_log2));
    }
    return ChunkLayout{frame, static_cast<std::uint8_t>(frame.leaf_depth() - chunk_log2)};
}

std::int64_t ChunkLayout::sample_spacing(std::uint8_t depth) const {
    WS_ASSERT(depth <= finest_depth_, "depth is finer than any chunk");
    return frame_.cell_edge(static_cast<std::uint8_t>(depth + chunk_log2));
}

spatial::WorldPos ChunkLayout::sample_position(spatial::CellKey chunk, unsigned x, unsigned y,
                                               unsigned z) const {
    WS_ASSERT(is_chunk(chunk), "key is finer than any chunk");
    const bool inside = x < chunk_edge && y < chunk_edge && z < chunk_edge;
    WS_ASSERT(inside, "sample coordinate outside the chunk");
    const std::int64_t spacing = sample_spacing(chunk.depth());
    const spatial::WorldPos origin = frame_.bounds(chunk).min;
    // Inside the chunk's own bounds, which the frame already proved representable.
    auto offset = [spacing](unsigned i) { return spacing * static_cast<std::int64_t>(i); };
    return {.x = origin.x + offset(x), .y = origin.y + offset(y), .z = origin.z + offset(z)};
}

std::optional<spatial::CellKey> ChunkLayout::chunk_at(spatial::WorldPos p,
                                                      std::uint8_t depth) const {
    if (depth > finest_depth_) {
        return std::nullopt;
    }
    return frame_.cell_at(p, depth);
}

} // namespace ws::terrain
