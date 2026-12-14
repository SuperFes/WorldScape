#include <ws/terrain/chunk.hpp>

#include <ws/core/assert.hpp>

#include <algorithm>

namespace ws::terrain {

namespace {

void require_coord(unsigned x, unsigned y, unsigned z) {
    const bool inside = x < chunk_edge && y < chunk_edge && z < chunk_edge;
    WS_ASSERT(inside, "sample coordinate outside the chunk");
}

} // namespace

ChunkSamples ChunkSamples::filled(Sample value) noexcept {
    ChunkSamples samples;
    samples.fill_ = value;
    return samples;
}

ChunkSamples ChunkSamples::from_dense(std::vector<Sample> samples) {
    WS_ASSERT(samples.size() == chunk_volume, "a dense chunk needs exactly chunk_volume samples");
    ChunkSamples out;
    out.dense_ = std::move(samples);
    return out;
}

Sample ChunkSamples::at(unsigned x, unsigned y, unsigned z) const {
    require_coord(x, y, z);
    return is_uniform() ? fill_ : dense_[index(x, y, z)];
}

void ChunkSamples::set(unsigned x, unsigned y, unsigned z, Sample value) {
    require_coord(x, y, z);
    if (is_uniform()) {
        if (value == fill_) {
            return;
        }
        dense_.assign(chunk_volume, fill_);
    }
    dense_[index(x, y, z)] = value;
}

Sample ChunkSamples::uniform_value() const {
    WS_ASSERT(is_uniform(), "uniform_value of a dense chunk");
    return fill_;
}

std::span<const Sample> ChunkSamples::dense() const {
    WS_ASSERT(!is_uniform(), "dense view of a uniform chunk");
    return dense_;
}

bool ChunkSamples::compact() {
    if (is_uniform()) {
        return false;
    }
    const Sample first = dense_.front();
    if (!std::ranges::all_of(dense_, [first](Sample s) { return s == first; })) {
        return false;
    }
    fill_ = first;
    dense_ = {};
    return true;
}

bool operator==(const ChunkSamples& a, const ChunkSamples& b) {
    if (a.is_uniform() && b.is_uniform()) {
        return a.fill_ == b.fill_;
    }
    if (!a.is_uniform() && !b.is_uniform()) {
        return a.dense_ == b.dense_;
    }
    const ChunkSamples& uniform = a.is_uniform() ? a : b;
    const ChunkSamples& dense = a.is_uniform() ? b : a;
    return std::ranges::all_of(dense.dense_, [&](Sample s) { return s == uniform.fill_; });
}

} // namespace ws::terrain
