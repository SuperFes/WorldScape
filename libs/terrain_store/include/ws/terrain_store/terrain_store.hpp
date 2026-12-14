#pragma once

#include <ws/core/result.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/terrain/chunk.hpp>
#include <ws/terrain/chunk_layout.hpp>

#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace ws::terrain_store {

// Which planet a store holds. Written when the store is created and read back on every open, so
// chunks are never interpreted against a different frame than the one they were cut from.
struct PlanetIdentity {
    spatial::OctreeFrame frame;
    std::uint64_t seed = 0;

    friend bool operator==(const PlanetIdentity&, const PlanetIdentity&) noexcept = default;
};

struct StoreStats {
    std::int64_t schema_version = 0;
    std::int64_t chunk_count = 0;
    // Size of the database itself, excluding the write-ahead log.
    std::int64_t database_bytes = 0;
};

// Persistent terrain of one planet: chunk snapshots keyed by cell. Backed by SQLite in WAL mode,
// so readers never block the writer. Calls are serialized internally and safe from any thread;
// for throughput, keep one store per I/O thread rather than sharing one.
class TerrainStore {
public:
    // Creates a store in a new or empty file. Fails if the file already holds a database.
    [[nodiscard]] static Result<TerrainStore> create(const std::filesystem::path& file,
                                                     const PlanetIdentity& planet);
    // Opens an existing store, bringing an older schema up to date. Fails for a file that is
    // not a terrain store or whose schema is newer than this build understands.
    [[nodiscard]] static Result<TerrainStore> open(const std::filesystem::path& file);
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

    [[nodiscard]] Result<StoreStats> stats();
    // One line for logs and reports.
    [[nodiscard]] std::string describe();

private:
    struct Impl;
    explicit TerrainStore(std::unique_ptr<Impl> impl) noexcept;

    std::unique_ptr<Impl> impl_;
};

// Bumped by each schema migration; a store at a higher version is refused.
inline constexpr std::int64_t schema_version = 1;

} // namespace ws::terrain_store
