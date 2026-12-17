#pragma once

#include <ws/core/result.hpp>
#include <ws/mesh/cluster_lod.hpp>
#include <ws/surface/lod_group.hpp>
#include <ws/surface/patch_source.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/zstd/zstd.hpp>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <tuple>
#include <vector>

namespace ws::surface {

// Changed whenever groups built from the same patches would come out differently.
inline constexpr std::uint32_t lod_builder_version = 1;

// Names everything the groups are built from: the patches' recipe, the options and the builder.
[[nodiscard]] std::uint64_t lod_recipe(std::uint64_t patch_recipe,
                                       const mesh::ClusterLodOptions& options) noexcept;

struct DrawnCluster {
    ClusterRef ref;
    mesh::Cluster cluster;

    friend bool operator==(const DrawnCluster&, const DrawnCluster&) = default;
};

// The ground's level of detail, group by group: read from the store when stored from the same
// recipe with no edit since reaching beneath it, otherwise built from the groups below, down to
// the patches. Groups exist only where patches hold ground. One per thread, like its patches.
class LodSource {
public:
    struct Settings {
        std::uint64_t recipe = 0;
        mesh::ClusterLodOptions options{};
        // Depth of the patches' cells.
        std::uint8_t patch_depth = 0;
        // Threads groups are simplified on; zero for one per hardware thread.
        unsigned threads = 1;
        // Given the patches about to be read, builds those not yet stored, perhaps many at once.
        // Without it each is built when first read.
        std::function<Status(std::span<const spatial::CellKey>)> prefetch;
    };

    struct Counters {
        std::size_t read = 0;
        std::size_t built = 0;
        // Reached by an edit, but their members came back the same.
        std::size_t kept = 0;
        // Stored from another recipe or reached by an edit since.
        std::size_t stale = 0;
        std::size_t patches = 0;
        // Rounds of building, and where their time went: finding what each group needs,
        // simplifying, and storing.
        std::size_t rounds = 0;
        double plan_ms = 0.0;
        double simplify_ms = 0.0;
        double store_ms = 0.0;
    };

    // Up to date with every edit recorded by the time it is made.
    [[nodiscard]] static Result<LodSource> create(terrain_store::TerrainStore& store,
                                                  PatchSource& patches, const Settings& settings);

    // The group at `level` whose cell is `cell`; one with no members where no ground is near.
    [[nodiscard]] Result<LodGroup> group(std::uint32_t level, const mesh::GroupCell& cell);

    // The clusters to draw from the view for it to look like full detail, under the groups at
    // `top` whose cells meet `region` (metres from the planet's centre). Together they make one
    // surface with no gaps or overlaps.
    [[nodiscard]] Result<std::vector<DrawnCluster>>
    select(const mesh::View& view, std::uint32_t top, const mesh::BoxBounds& region);

    [[nodiscard]] const Counters& counters() const noexcept { return counters_; }

private:
    using Key = std::tuple<std::uint32_t, std::int64_t, std::int64_t, std::int64_t>;
    using Missing = std::vector<Key>;
    struct Gathered;

    LodSource(terrain_store::TerrainStore& store, PatchSource& patches, Settings settings,
              std::uint64_t sequence, zstd::Compressor compressor,
              zstd::Decompressor decompressor) noexcept;

    // A group whose inputs are all there, ready to be simplified.
    struct Job {
        Key key;
        LodGroup out;
        std::vector<mesh::Cluster> members;
        std::vector<mesh::Cluster> reference;
        bool simplify = false;
        Result<mesh::SimplifiedGroup> result;
    };

    [[nodiscard]] Status ensure(const std::vector<Key>& wanted);
    [[nodiscard]] Status plan(const std::set<Key>& pending, std::vector<Job>& jobs,
                              std::set<Key>& next);
    [[nodiscard]] Result<bool> try_stored(const Key& key);
    // Nothing while something it needs is missing.
    [[nodiscard]] Result<std::optional<Job>> prepare(const Key& key, Missing& missing);
    [[nodiscard]] Status run(std::vector<Job>& jobs);
    // The job's group as stored, its result taken in.
    [[nodiscard]] Result<terrain_store::StoredLodGroup> finish(Job& job);
    [[nodiscard]] Result<bool> gather(const Key& key, Gathered& out, Missing& missing);
    [[nodiscard]] Status gather_patches(const Key& key, const mesh::BoxBounds& box, Gathered& out);
    [[nodiscard]] Result<bool> gather_lower(const Key& key, const mesh::BoxBounds& box,
                                            Gathered& out, Missing& missing);
    [[nodiscard]] Result<std::vector<mesh::Cluster>>
    descendants(const std::vector<ClusterRef>& members, std::uint32_t level, Missing& missing);
    // Null while the group that made it has not been found.
    [[nodiscard]] Result<const mesh::Cluster*> find(const ClusterRef& ref, Missing& missing);
    [[nodiscard]] Result<const std::vector<mesh::Cluster>*>
    patch_clusters(const std::array<std::int64_t, 3>& place);
    // Every patch the box meets, which this loads.
    [[nodiscard]] Result<spatial::WorldBox> patch_reach(const mesh::BoxBounds& box);
    // Whether the cell could hold members: false for the empty space around the ground.
    [[nodiscard]] Result<bool> has_ground(const Key& key);
    // Hands the patches under the level-0 cells not yet read to the prefetch, if any.
    [[nodiscard]] Status prefetch_under(const std::set<Key>& cells);
    // The same, for a cell whose cells below are all settled.
    [[nodiscard]] Result<bool> settle_ground(const Key& key);
    // The cell's box, grown by the margin rounding needs.
    [[nodiscard]] mesh::BoxBounds cell_box(const Key& key) const;
    [[nodiscard]] Result<bool> edited(const spatial::WorldBox& reach, std::uint64_t after);
    [[nodiscard]] std::vector<Key> cells_meeting(std::uint32_t level,
                                                 const mesh::BoxBounds& box) const;
    // The cells at `level` meeting the box that have ground near: the rest have no members.
    [[nodiscard]] Result<std::vector<Key>> cells_with_ground(std::uint32_t level,
                                                             const mesh::BoxBounds& box);

    terrain_store::TerrainStore* store_;
    PatchSource* patches_;
    Settings settings_;
    std::uint64_t sequence_ = 0;
    zstd::Compressor compressor_;
    zstd::Decompressor decompressor_;
    std::map<Key, LodGroup> groups_;
    // Stored but out of date: kept to compare with what rebuilding gathers.
    std::map<Key, LodGroup> stale_;
    std::set<Key> looked_up_;
    std::map<Key, bool> ground_;
    // Level-0 cells a cluster of a loaded patch touches.
    std::set<Key> touched_;
    std::map<std::array<std::int64_t, 3>, std::vector<mesh::Cluster>> patch_clusters_;
    Counters counters_;
};

} // namespace ws::surface
