#pragma once

#include <ws/core/result.hpp>
#include <ws/model/operation.hpp>
#include <ws/model/shape.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/terrain/chunk.hpp>
#include <ws/terrain/chunk_layout.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace ws::model {

// Raised whenever sampling changes so that the same history gives different chunks.
inline constexpr std::uint32_t sampler_version = 2;

// Where a chunk's samples sit, in model space, and how far apart.
struct ChunkFrame {
    // From the first sample to the last, inclusive.
    Box samples;
    double spacing = 0.0;
};

[[nodiscard]] Result<ChunkFrame> chunk_frame(const terrain::ChunkLayout& layout,
                                             spatial::CellKey key);

// How far past the samples an operation reading the field this far around a point needs the
// operations before it kept: the lookaround, plus how much farther from the surface the field may
// be at the points it reads than at the sample, on ground as steep as any the model makes.
[[nodiscard]] double lookaround_reach(double lookaround);

// The operations, in history order, that can change a sample of a chunk with this frame. Stored
// distances saturate, so an operation can be left out when it acts farther away than saturation
// reaches, plus however far the operations kept after it can still move values at the samples.
[[nodiscard]] std::vector<Operation> relevant_operations(std::span<const Operation> ops,
                                                         const ChunkFrame& frame);
// The same choice as one flag per operation.
[[nodiscard]] std::vector<bool> relevant_mask(std::span<const Operation> ops,
                                              const ChunkFrame& frame);

// The chunk's samples from the whole history; the same whether or not `ops` was narrowed with
// relevant_operations() first.
[[nodiscard]] Result<terrain::ChunkSamples> sample_chunk(const terrain::ChunkLayout& layout,
                                                         spatial::CellKey key,
                                                         std::span<const Operation> ops);

} // namespace ws::model
