#pragma once

#include <ws/spatial/cell_key.hpp>
#include <ws/terrain/sample.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::terrain {

// A chunk samples its cell on a 32^3 grid: sample (x, y, z) sits at the cell's minimum corner plus
// (x, y, z) sample spacings. Neighbouring chunks own the samples past the far faces, so every
// point in space belongs to exactly one chunk at each depth.
inline constexpr unsigned chunk_log2 = 5;
inline constexpr unsigned chunk_edge = 1U << chunk_log2;
inline constexpr std::size_t chunk_volume = std::size_t{chunk_edge} * chunk_edge * chunk_edge;

// The samples of one chunk. Most chunks are entirely sky or entirely rock, so a chunk whose
// samples are all equal is stored as that single sample until something sets one of them.
class ChunkSamples {
public:
    ChunkSamples() noexcept = default;

    [[nodiscard]] static ChunkSamples filled(Sample value) noexcept;
    // Takes chunk_volume samples in index() order.
    [[nodiscard]] static ChunkSamples from_dense(std::vector<Sample> samples);

    // x varies fastest, then y, then z.
    [[nodiscard]] static constexpr std::size_t index(unsigned x, unsigned y, unsigned z) noexcept {
        return x + (chunk_edge * (y + (std::size_t{chunk_edge} * z)));
    }

    [[nodiscard]] Sample at(unsigned x, unsigned y, unsigned z) const;
    void set(unsigned x, unsigned y, unsigned z, Sample value);

    // True when stored as one sample. A dense chunk may still hold equal samples until compact().
    [[nodiscard]] bool is_uniform() const noexcept { return dense_.empty(); }
    [[nodiscard]] Sample uniform_value() const;
    // Every sample in index() order; only for a chunk that is not stored uniform.
    [[nodiscard]] std::span<const Sample> dense() const;

    // Switches to uniform storage if every sample is equal; returns whether it did.
    bool compact();

    // Compares contents, however each side is stored.
    friend bool operator==(const ChunkSamples& a, const ChunkSamples& b);

private:
    Sample fill_ = open_space;
    // Empty while uniform, otherwise chunk_volume samples.
    std::vector<Sample> dense_;
};

// Where a chunk's contents came from, so a stale copy can be recognised: the generator that
// produced the base terrain and the last edit applied on top of it.
struct ChunkStamp {
    std::uint32_t generator = 0;
    std::uint64_t edit_sequence = 0;

    friend constexpr bool operator==(const ChunkStamp&, const ChunkStamp&) noexcept = default;
};

struct Chunk {
    spatial::CellKey key;
    ChunkStamp stamp;
    ChunkSamples samples;

    friend bool operator==(const Chunk&, const Chunk&) = default;
};

} // namespace ws::terrain
