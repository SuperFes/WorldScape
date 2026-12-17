#pragma once

#include <ws/core/result.hpp>
#include <ws/mesh/cluster_lod.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/zstd/zstd.hpp>

#include <array>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::surface {

// Where a cluster of the ground's level of detail comes from. Level 0: the patch at `place`, by
// its cell's position at the patch depth, cut into clusters. Above: the group at level - 1 whose
// cell is `place`. Either way `index` is its place in that list.
struct ClusterRef {
    std::uint32_t level = 0;
    std::array<std::int64_t, 3> place{};
    std::uint32_t index = 0;

    friend auto operator<=>(const ClusterRef&, const ClusterRef&) = default;
};

// One group of the ground's level of detail as kept: the clusters whose bounds' centres fall in
// its cell at its level, and what simplifying them made.
struct LodGroup {
    std::uint32_t level = 0;
    mesh::GroupCell cell{};
    // In order: what the clusters made follow from.
    std::vector<ClusterRef> members;
    // The members' content, so a group whose members came back the same need not be built again.
    std::uint64_t inputs = 0;
    // Whether the members simplified. When not, they go up a level as they are and `made` is
    // empty.
    bool simplified = false;
    std::vector<mesh::Cluster> made;
    double error = 0.0;
    mesh::Sphere bounds;
    // Every patch the group was built from lies inside: edits elsewhere cannot change it.
    spatial::WorldBox reach;

    friend bool operator==(const LodGroup&, const LodGroup&) = default;
};

// Most members or clusters made a stored group may hold.
inline constexpr std::size_t max_lod_group_clusters = std::size_t{1} << 16;

// The clusters' content in a word: equal clusters always give equal hashes.
[[nodiscard]] std::uint64_t hash_clusters(std::span<const mesh::Cluster> clusters) noexcept;

// A group as stored: positions to the bit, since neighbouring groups meet on identical vertices,
// compressed.
[[nodiscard]] Result<std::vector<std::byte>> encode_lod_group(const LodGroup& group,
                                                              zstd::Compressor& compressor);
// Safe on untrusted input.
[[nodiscard]] Result<LodGroup> decode_lod_group(std::span<const std::byte> data,
                                                zstd::Decompressor& decompressor);

} // namespace ws::surface
