#pragma once

#include <ws/core/result.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>

#include <cstdint>
#include <optional>

namespace ws::terrain {

// How chunks tile a planet's octree. Any cell down to finest_depth() can be a chunk; a chunk at
// finest_depth() samples at the octree's leaf size, and each depth above halves the resolution,
// which is what level of detail uses.
class ChunkLayout {
public:
    // Fails when the frame's leaf depth is shallower than one chunk's subdivision.
    [[nodiscard]] static Result<ChunkLayout> create(const spatial::OctreeFrame& frame);

    [[nodiscard]] const spatial::OctreeFrame& frame() const noexcept { return frame_; }
    [[nodiscard]] std::uint8_t finest_depth() const noexcept { return finest_depth_; }

    [[nodiscard]] bool is_chunk(spatial::CellKey key) const noexcept {
        return key.depth() <= finest_depth_;
    }

    // Distance between neighbouring samples of a chunk at `depth`, in world units.
    [[nodiscard]] std::int64_t sample_spacing(std::uint8_t depth) const;

    // World position of sample (x, y, z) of `chunk`.
    [[nodiscard]] spatial::WorldPos sample_position(spatial::CellKey chunk, unsigned x, unsigned y,
                                                    unsigned z) const;

    // The chunk at `depth` containing `p`; nullopt outside the root or for a depth that is no
    // chunk.
    [[nodiscard]] std::optional<spatial::CellKey> chunk_at(spatial::WorldPos p,
                                                           std::uint8_t depth) const;

    friend bool operator==(const ChunkLayout&, const ChunkLayout&) noexcept = default;

private:
    ChunkLayout(const spatial::OctreeFrame& frame, std::uint8_t finest_depth) noexcept
        : frame_{frame}, finest_depth_{finest_depth} {}

    spatial::OctreeFrame frame_;
    std::uint8_t finest_depth_;
};

} // namespace ws::terrain
