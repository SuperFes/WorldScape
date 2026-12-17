#pragma once

#include <ws/core/result.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/terrain/chunk.hpp>
#include <ws/terrain/chunk_layout.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace ws::terrain_store {

// Which planet a store holds. Written when the store is created and read back on every open, so
// chunks are never interpreted against a different frame than the one they were cut from.
struct PlanetIdentity {
    spatial::OctreeFrame frame;
    std::uint64_t seed = 0;

    friend bool operator==(const PlanetIdentity&, const PlanetIdentity&) noexcept = default;
};

// An edit as submitted. Its payload is opaque here: `kind` says how the editing layer encodes it.
struct EditRequest {
    std::uint64_t author = 0;
    std::uint16_t kind = 0;
    // Must contain every point whose sample the edit can change, blending margins included.
    spatial::WorldBox bounds;
    std::vector<std::byte> payload;
};

// Named planet data, as put_planet_data() takes it.
struct PlanetDatum {
    std::string name;
    std::vector<std::byte> data;
};

// Changes committed together or not at all.
struct Batch {
    std::vector<EditRequest> edits;
    std::vector<PlanetDatum> data;
};

// A stored edit. Sequences start at 1, only increase and are never reused, so a chunk stamped
// with sequence n has every edit up to n applied.
struct EditRecord {
    std::uint64_t sequence = 0;
    // Unix time in milliseconds, for people reading the log; replay order is the sequence.
    std::int64_t recorded_at_ms = 0;
    std::uint64_t author = 0;
    std::uint16_t kind = 0;
    spatial::WorldBox bounds;
    std::vector<std::byte> payload;

    friend bool operator==(const EditRecord&, const EditRecord&) = default;
};

// What the index knows of an edit without reading its payload.
struct EditHeader {
    std::uint64_t sequence = 0;
    std::uint16_t kind = 0;
    spatial::WorldBox bounds;

    friend bool operator==(const EditHeader&, const EditHeader&) = default;
};

inline constexpr std::size_t max_edit_payload = std::size_t{1} << 20;

// A cell's ground as the surface layer stores it, its encoding opaque here.
struct StoredPatch {
    spatial::CellKey key;
    // Names everything the patch was generated from; one generated otherwise must be rebuilt.
    std::uint64_t recipe = 0;
    // Every edit up to this sequence is applied to it.
    std::uint64_t edit_sequence = 0;
    // Initialized explicitly so designated initializers may leave it out.
    std::vector<std::byte> data{}; // NOLINT(readability-redundant-member-init)
    friend bool operator==(const StoredPatch&, const StoredPatch&) = default;
};

// One level-of-detail group of the ground as the surface layer stores it, its encoding opaque here.
struct StoredLodGroup {
    std::uint32_t level = 0;
    // The group's cell on its level's grid.
    std::array<std::int64_t, 3> cell{};
    // Names everything the group was built from; one built otherwise must be rebuilt.
    std::uint64_t recipe = 0;
    // Every edit up to this sequence is reflected in it.
    std::uint64_t edit_sequence = 0;
    // Initialized explicitly so designated initializers may leave it out.
    std::vector<std::byte> data{}; // NOLINT(readability-redundant-member-init)
    friend bool operator==(const StoredLodGroup&, const StoredLodGroup&) = default;
};

struct StoreStats {
    std::int64_t schema_version = 0;
    std::int64_t chunk_count = 0;
    std::int64_t edit_count = 0;
    std::int64_t patch_count = 0;
    // Size of the database itself, excluding the write-ahead log.
    std::int64_t database_bytes = 0;
};

// Persistent terrain of one planet: chunk snapshots keyed by cell and the log of edits made on
// top of generation. Backed by SQLite in WAL mode, so readers never block the writer. Calls are
// serialized internally and safe from any thread; for throughput, keep one store per I/O thread
// rather than sharing one.
class TerrainStore {
public:
    // Creates a store in a new or empty file. Fails if the file already holds a database.
    [[nodiscard]] static Result<TerrainStore> create(const std::filesystem::path& file,
                                                     const PlanetIdentity& planet);
    // Opens an existing store, bringing an older schema up to date. Fails for a file that is
    // not a terrain store or whose schema is newer than this build understands.
    [[nodiscard]] static Result<TerrainStore> open(const std::filesystem::path& file);
    // Another connection to the same file, for another thread: connections read side by side,
    // where one connection serves its callers one at a time. Unsupported for a store in memory.
    [[nodiscard]] Result<TerrainStore> connect() const;
    // A store that lives only as long as this object.
    [[nodiscard]] static Result<TerrainStore> create_in_memory(const PlanetIdentity& planet);

    TerrainStore(TerrainStore&&) noexcept;
    TerrainStore& operator=(TerrainStore&&) noexcept;
    TerrainStore(const TerrainStore&) = delete;
    TerrainStore& operator=(const TerrainStore&) = delete;
    ~TerrainStore();

    [[nodiscard]] const PlanetIdentity& planet() const noexcept;
    [[nodiscard]] const terrain::ChunkLayout& layout() const noexcept;

    // Inserts or replaces. Keys must be chunks of this planet's layout.
    [[nodiscard]] Status put_chunk(const terrain::Chunk& chunk);
    // All or none, in one transaction.
    [[nodiscard]] Status put_chunks(std::span<const terrain::Chunk> chunks);
    // nullopt when the chunk was never stored.
    [[nodiscard]] Result<std::optional<terrain::Chunk>> get_chunk(spatial::CellKey key);
    // Whether there was a chunk to erase.
    [[nodiscard]] Result<bool> erase_chunk(spatial::CellKey key);

    // Stored chunks at `depth` inside `region`, in key order.
    [[nodiscard]] Result<std::vector<spatial::CellKey>> chunks_within(spatial::CellKey region,
                                                                      std::uint8_t depth);

    // Inserts or replaces the cell's ground. Keys must be cells of this planet's frame.
    [[nodiscard]] Status put_patch(const StoredPatch& patch);
    // nullopt when the cell's ground was never stored.
    [[nodiscard]] Result<std::optional<StoredPatch>> get_patch(spatial::CellKey key);
    // Whether there was a patch to erase.
    [[nodiscard]] Result<bool> erase_patch(spatial::CellKey key);
    // Inserts or replaces a level-of-detail group.
    [[nodiscard]] Status put_lod_group(const StoredLodGroup& group);
    // Many in one transaction: all or none.
    [[nodiscard]] Status put_lod_groups(std::span<const StoredLodGroup> groups);
    // nullopt when the group was never stored.
    [[nodiscard]] Result<std::optional<StoredLodGroup>>
    get_lod_group(std::uint32_t level, const std::array<std::int64_t, 3>& cell);

    // Appends to the edit log and returns the new edit's sequence. The bounds must be non-empty
    // and overlap the planet's root.
    [[nodiscard]] Result<std::uint64_t> append_edit(const EditRequest& edit);
    // Stores the batch's planet data and appends its edits in order, all in one transaction;
    // returns the edits' sequences. If anything is refused, nothing is kept.
    [[nodiscard]] Result<std::vector<std::uint64_t>> commit(const Batch& batch);
    [[nodiscard]] Result<std::optional<EditRecord>> get_edit(std::uint64_t sequence);
    // Edits after `after_sequence` whose bounds intersect `chunk`, in sequence order: what must be
    // replayed onto a copy of the chunk stamped with `after_sequence`.
    [[nodiscard]] Result<std::vector<EditRecord>> edits_affecting(spatial::CellKey chunk,
                                                                  std::uint64_t after_sequence);
    // Edits after `after_sequence` whose bounds overlap `region`, in sequence order; none for a
    // region outside the planet's octree.
    [[nodiscard]] Result<std::vector<EditRecord>> edits_overlapping(const spatial::WorldBox& region,
                                                                    std::uint64_t after_sequence);
    // The same edits' headers alone: for readers that keep payloads they have decoded before.
    [[nodiscard]] Result<std::vector<EditHeader>>
    edit_headers_overlapping(const spatial::WorldBox& region, std::uint64_t after_sequence);
    // 0 when the log is empty.
    [[nodiscard]] Result<std::uint64_t> latest_edit_sequence();

    // Planet-scale inputs to generation, such as planet fields, under names of 1 to 64 characters
    // of [a-z0-9._-]; a put replaces what the name held. The store keeps the bytes as they are:
    // what they mean and how damage is caught belong to the format written into them.
    [[nodiscard]] Status put_planet_data(std::string_view name, std::span<const std::byte> data);
    [[nodiscard]] Result<std::optional<std::vector<std::byte>>>
    get_planet_data(std::string_view name);

    [[nodiscard]] Result<StoreStats> stats();
    // One line for logs and reports.
    [[nodiscard]] std::string describe();

private:
    struct Impl;
    explicit TerrainStore(std::unique_ptr<Impl> impl) noexcept;

    std::unique_ptr<Impl> impl_;
};

// Bumped by each schema migration; a store at a higher version is refused.
inline constexpr std::int64_t schema_version = 5;

} // namespace ws::terrain_store
