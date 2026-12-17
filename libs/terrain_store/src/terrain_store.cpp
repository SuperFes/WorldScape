#include <ws/terrain_store/terrain_store.hpp>

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/sqlite/sqlite.hpp>
#include <ws/terrain/chunk_codec.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <format>
#include <limits>
#include <map>
#include <mutex>
#include <optional>
#include <string_view>
#include <tuple>
#include <utility>

namespace ws::terrain_store {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("terrain.store");
    return id;
}

// "WSTR" in SQLite's header, so tools and this code can tell a terrain store from other databases.
constexpr std::int64_t application_id = 0x57535452;

// Entry i takes the schema from version i to version i + 1.
constexpr std::array<std::string_view, 5> migrations{
    R"sql(
CREATE TABLE planet (
    id            INTEGER PRIMARY KEY CHECK (id = 1),
    centre_x      INTEGER NOT NULL,
    centre_y      INTEGER NOT NULL,
    centre_z      INTEGER NOT NULL,
    root_exponent INTEGER NOT NULL,
    leaf_depth    INTEGER NOT NULL,
    chunk_log2    INTEGER NOT NULL,
    seed          INTEGER NOT NULL
) STRICT;

-- Keys are 16-byte big-endian cell keys, so byte order is key order and a cell's descendants at
-- one depth are a single BETWEEN range.
CREATE TABLE chunks (
    key           BLOB PRIMARY KEY CHECK (length(key) = 16),
    generator     INTEGER NOT NULL,
    edit_sequence INTEGER NOT NULL,
    data          BLOB NOT NULL
) STRICT;
)sql",
    R"sql(
-- AUTOINCREMENT so a sequence is never reused, even after the newest edit is deleted.
CREATE TABLE edits (
    sequence    INTEGER PRIMARY KEY AUTOINCREMENT,
    recorded_at INTEGER NOT NULL,
    author      INTEGER NOT NULL,
    kind        INTEGER NOT NULL,
    min_x       INTEGER NOT NULL,
    min_y       INTEGER NOT NULL,
    min_z       INTEGER NOT NULL,
    max_x       INTEGER NOT NULL,
    max_y       INTEGER NOT NULL,
    max_z       INTEGER NOT NULL,
    payload     BLOB NOT NULL
) STRICT;

-- Each edit is indexed under the few cells, at the deepest depth that needs at most two per
-- axis, that cover its bounds. Cells nest or are disjoint, so a chunk finds every edit touching
-- it among its own ancestors and its descendants.
CREATE TABLE edit_cells (
    cell     BLOB NOT NULL CHECK (length(cell) = 16),
    sequence INTEGER NOT NULL REFERENCES edits (sequence) ON DELETE CASCADE,
    PRIMARY KEY (cell, sequence)
) STRICT, WITHOUT ROWID;
CREATE INDEX edit_cells_by_sequence ON edit_cells (sequence);
)sql",
    R"sql(
-- Planet-scale inputs to generation, such as planet fields. Rowid table: blobs run to megabytes.
CREATE TABLE planet_data (
    name TEXT NOT NULL UNIQUE CHECK (length(name) BETWEEN 1 AND 64),
    data BLOB NOT NULL
) STRICT;
)sql",
    R"sql(
-- Each cell's ground as a solid, encoded by the surface layer; the recipe is its 64 bits as stored.
CREATE TABLE patches (
    key           BLOB PRIMARY KEY CHECK (length(key) = 16),
    recipe        INTEGER NOT NULL,
    edit_sequence INTEGER NOT NULL,
    data          BLOB NOT NULL
) STRICT;
)sql",
    R"sql(
-- The ground's level-of-detail groups, each keyed by its level and its cell on that level's grid,
-- encoded by the surface layer.
CREATE TABLE lod_groups (
    level         INTEGER NOT NULL CHECK (level >= 0),
    x             INTEGER NOT NULL,
    y             INTEGER NOT NULL,
    z             INTEGER NOT NULL,
    recipe        INTEGER NOT NULL,
    edit_sequence INTEGER NOT NULL,
    data          BLOB NOT NULL,
    PRIMARY KEY (level, x, y, z)
) STRICT;
)sql",
};
static_assert(migrations.size() == schema_version);

std::array<std::byte, 16> key_blob(U128 bits) {
    std::array<std::byte, 16> out{};
    for (std::size_t i = 0; i < 8; ++i) {
        const unsigned shift = 8U * static_cast<unsigned>(7 - i);
        out.at(i) = static_cast<std::byte>((bits.hi >> shift) & 0xFFU);
        out.at(8 + i) = static_cast<std::byte>((bits.lo >> shift) & 0xFFU);
    }
    return out;
}

Result<spatial::CellKey> key_from_blob(std::span<const std::byte> blob) {
    if (blob.size() != 16) {
        return make_error(ErrorCode::Corrupt, std::format("stored key is {} bytes", blob.size()));
    }
    U128 bits;
    for (std::size_t i = 0; i < 8; ++i) {
        bits.hi = (bits.hi << 8U) | std::to_integer<std::uint64_t>(blob[i]);
        bits.lo = (bits.lo << 8U) | std::to_integer<std::uint64_t>(blob[8 + i]);
    }
    const auto key = spatial::CellKey::from_bits(bits);
    if (!key) {
        return make_error(ErrorCode::Corrupt, "stored key is not a valid cell key");
    }
    return *key;
}

Result<std::int64_t> query_int(sqlite::Database& db, std::string_view sql) {
    auto statement = db.prepare(sql);
    if (!statement) {
        return std::unexpected{std::move(statement.error())};
    }
    auto row = statement->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return make_error(ErrorCode::Corrupt, std::format("'{}' returned no row", sql));
    }
    return statement->column_int(0);
}

// Resets a statement when it goes out of scope, so no read stays open between calls.
class Using {
public:
    explicit Using(sqlite::Statement& statement) noexcept : statement_{statement} {}
    Using(const Using&) = delete;
    Using& operator=(const Using&) = delete;
    Using(Using&&) = delete;
    Using& operator=(Using&&) = delete;
    ~Using() { statement_.reset(); }

    sqlite::Statement* operator->() const noexcept { return &statement_; }
    sqlite::Statement& operator*() const noexcept { return statement_; }

private:
    sqlite::Statement& statement_;
};

// 1 to 64 characters of [a-z0-9._-], so names stay readable in tools and safe in messages.
Status check_data_name(std::string_view name) {
    const bool allowed =
        !name.empty() && name.size() <= 64 && std::ranges::all_of(name, [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' || c == '_' ||
                   c == '-';
        });
    if (!allowed) {
        return make_error(ErrorCode::InvalidArgument,
                          "planet data names are 1 to 64 characters of [a-z0-9._-]");
    }
    return {};
}

struct Statements {
    sqlite::Statement put;
    sqlite::Statement get;
    sqlite::Statement erase;
    sqlite::Statement within;
    sqlite::Statement insert_edit;
    sqlite::Statement insert_edit_cell;
    sqlite::Statement get_edit;
    sqlite::Statement headers_in_cells;
    sqlite::Statement put_data;
    sqlite::Statement get_data;
    sqlite::Statement put_patch;
    sqlite::Statement get_patch;
    sqlite::Statement erase_patch;
    sqlite::Statement put_lod;
    sqlite::Statement get_lod;

    static Result<Statements> prepare(sqlite::Database& db) {
        auto put = db.prepare(
            "INSERT INTO chunks (key, generator, edit_sequence, data) VALUES (?1, ?2, ?3, ?4) "
            "ON CONFLICT (key) DO UPDATE SET generator = excluded.generator, "
            "edit_sequence = excluded.edit_sequence, data = excluded.data");
        auto get = db.prepare("SELECT generator, edit_sequence, data FROM chunks WHERE key = ?1");
        auto erase = db.prepare("DELETE FROM chunks WHERE key = ?1");
        auto within = db.prepare("SELECT key FROM chunks WHERE key BETWEEN ?1 AND ?2 ORDER BY key");
        auto insert_edit = db.prepare(
            "INSERT INTO edits (recorded_at, author, kind, min_x, min_y, min_z, max_x, max_y, "
            "max_z, payload) VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7, ?8, ?9, ?10)");
        auto insert_edit_cell =
            db.prepare("INSERT INTO edit_cells (cell, sequence) VALUES (?1, ?2)");
        auto get_edit = db.prepare("SELECT recorded_at, author, kind, min_x, min_y, min_z, max_x, "
                                   "max_y, max_z, payload FROM edits WHERE sequence = ?1");
        auto headers_in_cells = db.prepare(
            "SELECT e.sequence, e.kind, e.min_x, e.min_y, e.min_z, e.max_x, e.max_y, e.max_z "
            "FROM edit_cells c JOIN edits e ON e.sequence = c.sequence "
            "WHERE c.cell BETWEEN ?1 AND ?2 AND c.sequence > ?3");
        auto put_data = db.prepare("INSERT INTO planet_data (name, data) VALUES (?1, ?2) "
                                   "ON CONFLICT (name) DO UPDATE SET data = excluded.data");
        auto get_data = db.prepare("SELECT data FROM planet_data WHERE name = ?1");
        auto put_patch = db.prepare(
            "INSERT INTO patches (key, recipe, edit_sequence, data) VALUES (?1, ?2, ?3, ?4) "
            "ON CONFLICT (key) DO UPDATE SET recipe = excluded.recipe, "
            "edit_sequence = excluded.edit_sequence, data = excluded.data");
        auto get_patch =
            db.prepare("SELECT recipe, edit_sequence, data FROM patches WHERE key = ?1");
        auto erase_patch = db.prepare("DELETE FROM patches WHERE key = ?1");
        auto put_lod =
            db.prepare("INSERT INTO lod_groups (level, x, y, z, recipe, edit_sequence, data) "
                       "VALUES (?1, ?2, ?3, ?4, ?5, ?6, ?7) "
                       "ON CONFLICT (level, x, y, z) DO UPDATE SET recipe = excluded.recipe, "
                       "edit_sequence = excluded.edit_sequence, data = excluded.data");
        auto get_lod = db.prepare("SELECT recipe, edit_sequence, data FROM lod_groups "
                                  "WHERE level = ?1 AND x = ?2 AND y = ?3 AND z = ?4");
        for (const auto* each : {&put, &get, &erase, &within, &insert_edit, &insert_edit_cell,
                                 &get_edit, &headers_in_cells, &put_data, &get_data, &put_patch,
                                 &get_patch, &erase_patch, &put_lod, &get_lod}) {
            if (!*each) {
                return std::unexpected{each->error()};
            }
        }
        return Statements{.put = std::move(*put),
                          .get = std::move(*get),
                          .erase = std::move(*erase),
                          .within = std::move(*within),
                          .insert_edit = std::move(*insert_edit),
                          .insert_edit_cell = std::move(*insert_edit_cell),
                          .get_edit = std::move(*get_edit),
                          .headers_in_cells = std::move(*headers_in_cells),
                          .put_data = std::move(*put_data),
                          .get_data = std::move(*get_data),
                          .put_patch = std::move(*put_patch),
                          .get_patch = std::move(*get_patch),
                          .erase_patch = std::move(*erase_patch),
                          .put_lod = std::move(*put_lod),
                          .get_lod = std::move(*get_lod)};
    }
};

Status check_new(sqlite::Database& db) {
    auto app = query_int(db, "PRAGMA application_id");
    auto objects = query_int(db, "SELECT count(*) FROM sqlite_schema");
    if (!app || !objects) {
        return std::unexpected{app ? objects.error() : app.error()};
    }
    if (*app == application_id) {
        return make_error(ErrorCode::AlreadyExists, "a terrain store already exists there");
    }
    if (*app != 0 || *objects != 0) {
        return make_error(ErrorCode::InvalidArgument, "the file already holds another database");
    }
    return db.execute(std::format("PRAGMA application_id = {}", application_id));
}

Result<std::int64_t> check_existing(sqlite::Database& db) {
    auto app = query_int(db, "PRAGMA application_id");
    if (!app) {
        return std::unexpected{std::move(app.error())};
    }
    if (*app != application_id) {
        return make_error(ErrorCode::InvalidArgument, "not a WorldScape terrain store");
    }
    auto version = db.user_version();
    if (!version) {
        return std::unexpected{std::move(version.error())};
    }
    if (*version < 1) {
        return make_error(ErrorCode::Corrupt,
                          std::format("terrain store schema version {}", *version));
    }
    if (*version > schema_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("terrain store schema v{} is newer than this build (v{})",
                                      *version, schema_version));
    }
    return *version;
}

Status migrate(sqlite::Database& db, std::int64_t from) {
    for (std::int64_t v = from; v < schema_version; ++v) {
        if (auto applied = db.execute(migrations.at(static_cast<std::size_t>(v))); !applied) {
            return std::unexpected{std::move(applied.error())};
        }
        log::info(channel(), "terrain store schema migrated to v{}", v + 1);
    }
    return db.set_user_version(schema_version);
}

Status insert_planet(sqlite::Database& db, const PlanetIdentity& planet) {
    auto insert =
        db.prepare("INSERT INTO planet (id, centre_x, centre_y, centre_z, root_exponent, "
                   "leaf_depth, chunk_log2, seed) VALUES (1, ?1, ?2, ?3, ?4, ?5, ?6, ?7)");
    if (!insert) {
        return std::unexpected{std::move(insert.error())};
    }
    const auto& f = planet.frame;
    for (const auto& bound :
         {insert->bind_int(1, f.centre().x), insert->bind_int(2, f.centre().y),
          insert->bind_int(3, f.centre().z), insert->bind_int(4, f.root_exponent()),
          insert->bind_int(5, f.leaf_depth()), insert->bind_int(6, terrain::chunk_log2),
          insert->bind_int(7, std::bit_cast<std::int64_t>(planet.seed))}) {
        if (!bound) {
            return bound;
        }
    }
    return insert->run();
}

Result<PlanetIdentity> load_planet(sqlite::Database& db) {
    auto select = db.prepare("SELECT centre_x, centre_y, centre_z, root_exponent, leaf_depth, "
                             "chunk_log2, seed FROM planet WHERE id = 1");
    if (!select) {
        return std::unexpected{std::move(select.error())};
    }
    auto row = select->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return make_error(ErrorCode::Corrupt, "terrain store has no planet record");
    }
    std::array<std::int64_t, 7> v{};
    for (std::size_t i = 0; i < v.size(); ++i) {
        auto value = select->column_int(static_cast<int>(i));
        if (!value) {
            return std::unexpected{std::move(value.error())};
        }
        v.at(i) = *value;
    }
    const auto [x, y, z, root_exponent, leaf_depth, log2, seed] = v;
    if (std::cmp_not_equal(log2, terrain::chunk_log2)) {
        return make_error(
            ErrorCode::Unsupported,
            std::format("store uses 2^{} chunks, this build 2^{}", log2, terrain::chunk_log2));
    }
    const auto in_byte = [](std::int64_t n) { return n >= 0 && n <= 255; };
    if (!in_byte(root_exponent) || !in_byte(leaf_depth)) {
        return make_error(ErrorCode::Corrupt, "planet record holds an impossible frame");
    }
    auto frame = spatial::OctreeFrame::create({.x = x, .y = y, .z = z},
                                              static_cast<std::uint8_t>(root_exponent),
                                              static_cast<std::uint8_t>(leaf_depth));
    if (!frame) {
        return make_error(
            ErrorCode::Corrupt,
            std::format("planet record holds an invalid frame: {}", frame.error().message));
    }
    return PlanetIdentity{.frame = *frame, .seed = std::bit_cast<std::uint64_t>(seed)};
}

} // namespace

namespace {

// Everything a store needs, assembled before the store itself exists.
struct Parts {
    sqlite::Database db;
    Statements statements;
    terrain::ChunkCodec codec;
    PlanetIdentity planet;
    terrain::ChunkLayout layout;
};

} // namespace

struct TerrainStore::Impl {
    Impl(Parts parts, std::optional<std::filesystem::path> path) noexcept
        : db{std::move(parts.db)}, statements{std::move(parts.statements)},
          codec{std::move(parts.codec)}, planet{parts.planet}, layout{parts.layout},
          file{std::move(path)} {}

    std::mutex mutex;
    sqlite::Database db;
    Statements statements;
    terrain::ChunkCodec codec;
    PlanetIdentity planet;
    terrain::ChunkLayout layout;
    // None for a store in memory, which no other connection can reach.
    std::optional<std::filesystem::path> file;

    Status put(const terrain::Chunk& chunk);
    // Without a transaction or the lock, which the caller holds.
    Result<std::int64_t> insert_edit(const EditRequest& edit);
    Status put_data(std::string_view name, std::span<const std::byte> data);
    // Edits after `after_sequence` whose bounds overlap `region`, found through the index under
    // `cells`, which must together cover the region.
    // Headers of the edits after `after_sequence` indexed where they can reach `cells` and whose
    // bounds intersect `region`, by sequence.
    Result<std::vector<EditHeader>> headers_reaching(std::span<const spatial::CellKey> cells,
                                                     const spatial::WorldBox& region,
                                                     std::uint64_t after_sequence);
    // The edits `headers` name, in their order.
    Result<std::vector<EditRecord>> read_edits(std::span<const EditHeader> headers);
};

namespace {

// Opens, migrates and, when `creating` is set, initialises; then loads the planet back from the
// file so a created store and a reopened one are built the same way.
Result<Parts> assemble(sqlite::Database db, const PlanetIdentity* creating, std::string_view name);

} // namespace

TerrainStore::TerrainStore(std::unique_ptr<Impl> impl) noexcept : impl_{std::move(impl)} {}
TerrainStore::TerrainStore(TerrainStore&&) noexcept = default;
TerrainStore& TerrainStore::operator=(TerrainStore&&) noexcept = default;
TerrainStore::~TerrainStore() = default;

Result<TerrainStore> TerrainStore::create(const std::filesystem::path& file,
                                          const PlanetIdentity& planet) {
    auto db = sqlite::Database::open(file, {.mode = sqlite::OpenMode::Create});
    if (!db) {
        return std::unexpected{std::move(db.error())};
    }
    auto parts = assemble(std::move(*db), &planet, file.string());
    if (!parts) {
        return std::unexpected{std::move(parts.error())};
    }
    return TerrainStore{std::make_unique<Impl>(std::move(*parts), file)};
}

Result<TerrainStore> TerrainStore::open(const std::filesystem::path& file) {
    auto db = sqlite::Database::open(file, {.mode = sqlite::OpenMode::ReadWrite});
    if (!db) {
        return std::unexpected{std::move(db.error())};
    }
    auto parts = assemble(std::move(*db), nullptr, file.string());
    if (!parts) {
        return std::unexpected{std::move(parts.error())};
    }
    return TerrainStore{std::make_unique<Impl>(std::move(*parts), file)};
}

Result<TerrainStore> TerrainStore::connect() const {
    if (!impl_->file) {
        return make_error(ErrorCode::Unsupported, "a store in memory has no other connections");
    }
    return open(*impl_->file);
}

Result<TerrainStore> TerrainStore::create_in_memory(const PlanetIdentity& planet) {
    auto db = sqlite::Database::open_memory();
    if (!db) {
        return std::unexpected{std::move(db.error())};
    }
    auto parts = assemble(std::move(*db), &planet, ":memory:");
    if (!parts) {
        return std::unexpected{std::move(parts.error())};
    }
    return TerrainStore{std::make_unique<Impl>(std::move(*parts), std::nullopt)};
}

namespace {

Result<Parts> assemble(sqlite::Database db, const PlanetIdentity* creating, std::string_view name) {
    // WAL cannot be switched on inside a transaction; in-memory databases keep their own journal.
    if (auto set = db.execute("PRAGMA journal_mode = WAL; PRAGMA synchronous = NORMAL;"); !set) {
        return std::unexpected{std::move(set.error())};
    }
    {
        auto tx = sqlite::Transaction::begin(db);
        if (!tx) {
            return std::unexpected{std::move(tx.error())};
        }
        std::int64_t from = 0;
        if (creating != nullptr) {
            if (auto fresh = check_new(db); !fresh) {
                return std::unexpected{std::move(fresh.error())};
            }
        } else {
            auto version = check_existing(db);
            if (!version) {
                return std::unexpected{std::move(version.error())};
            }
            from = *version;
        }
        if (auto migrated = migrate(db, from); !migrated) {
            return std::unexpected{std::move(migrated.error())};
        }
        if (creating != nullptr) {
            if (auto inserted = insert_planet(db, *creating); !inserted) {
                return std::unexpected{std::move(inserted.error())};
            }
        }
        if (auto committed = tx->commit(); !committed) {
            return std::unexpected{std::move(committed.error())};
        }
    }

    auto planet = load_planet(db);
    if (!planet) {
        return std::unexpected{std::move(planet.error())};
    }
    auto layout = terrain::ChunkLayout::create(planet->frame);
    if (!layout) {
        return make_error(ErrorCode::Corrupt,
                          std::format("planet cannot hold chunks: {}", layout.error().message));
    }
    auto statements = Statements::prepare(db);
    if (!statements) {
        return std::unexpected{std::move(statements.error())};
    }
    auto codec = terrain::ChunkCodec::create();
    if (!codec) {
        return std::unexpected{std::move(codec.error())};
    }
    log::info(channel(), "{} terrain store '{}': {}", creating != nullptr ? "created" : "opened",
              name, planet->frame.describe());
    return Parts{.db = std::move(db),
                 .statements = std::move(*statements),
                 .codec = std::move(*codec),
                 .planet = *planet,
                 .layout = *layout};
}

} // namespace

const PlanetIdentity& TerrainStore::planet() const noexcept {
    return impl_->planet;
}

const terrain::ChunkLayout& TerrainStore::layout() const noexcept {
    return impl_->layout;
}

Status TerrainStore::Impl::put(const terrain::Chunk& chunk) {
    if (!layout.is_chunk(chunk.key)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{} is finer than any chunk", chunk.key.to_string()));
    }
    if (chunk.stamp.edit_sequence >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
        return make_error(ErrorCode::OutOfRange, "edit sequence does not fit the store");
    }
    auto bytes = codec.encode(chunk);
    if (!bytes) {
        return std::unexpected{std::move(bytes.error())};
    }
    const Using put{statements.put};
    for (const auto& bound :
         {put->bind_blob(1, key_blob(chunk.key.bits())), put->bind_int(2, chunk.stamp.generator),
          put->bind_int(3, static_cast<std::int64_t>(chunk.stamp.edit_sequence)),
          put->bind_blob(4, *bytes)}) {
        if (!bound) {
            return bound;
        }
    }
    return put->run();
}

Status TerrainStore::put_chunk(const terrain::Chunk& chunk) {
    const std::scoped_lock lock{impl_->mutex};
    return impl_->put(chunk);
}

Status TerrainStore::put_chunks(std::span<const terrain::Chunk> chunks) {
    const std::scoped_lock lock{impl_->mutex};
    auto tx = sqlite::Transaction::begin(impl_->db);
    if (!tx) {
        return std::unexpected{std::move(tx.error())};
    }
    for (const auto& chunk : chunks) {
        if (auto stored = impl_->put(chunk); !stored) {
            return stored;
        }
    }
    return tx->commit();
}

Result<std::optional<terrain::Chunk>> TerrainStore::get_chunk(spatial::CellKey key) {
    const std::scoped_lock lock{impl_->mutex};
    const Using get{impl_->statements.get};
    if (auto bound = get->bind_blob(1, key_blob(key.bits())); !bound) {
        return std::unexpected{std::move(bound.error())};
    }
    auto row = get->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return std::nullopt;
    }
    auto generator = get->column_int(0);
    auto sequence = get->column_int(1);
    auto data = get->column_blob(2);
    for (const auto* column : {&generator, &sequence}) {
        if (!*column) {
            return std::unexpected{column->error()};
        }
    }
    if (!data) {
        return std::unexpected{std::move(data.error())};
    }
    auto chunk = impl_->codec.decode(*data);
    if (!chunk) {
        return std::unexpected{std::move(chunk.error())};
    }
    const bool consistent = chunk->key == key &&
                            std::cmp_equal(chunk->stamp.generator, *generator) &&
                            std::cmp_equal(chunk->stamp.edit_sequence, *sequence);
    if (!consistent) {
        return make_error(ErrorCode::Corrupt,
                          std::format("stored chunk {} disagrees with its row", key.to_string()));
    }
    return std::optional{std::move(*chunk)};
}

Result<bool> TerrainStore::erase_chunk(spatial::CellKey key) {
    const std::scoped_lock lock{impl_->mutex};
    const Using erase{impl_->statements.erase};
    if (auto bound = erase->bind_blob(1, key_blob(key.bits())); !bound) {
        return std::unexpected{std::move(bound.error())};
    }
    if (auto ran = erase->run(); !ran) {
        return std::unexpected{std::move(ran.error())};
    }
    return impl_->db.changes() > 0;
}

Result<std::vector<spatial::CellKey>> TerrainStore::chunks_within(spatial::CellKey region,
                                                                  std::uint8_t depth) {
    const std::scoped_lock lock{impl_->mutex};
    const auto range = region.descendants(depth);
    if (!range || depth > impl_->layout.finest_depth()) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("no chunks of {} at depth {}", region.to_string(), depth));
    }
    const Using within{impl_->statements.within};
    for (const auto& bound : {within->bind_blob(1, key_blob(range->first)),
                              within->bind_blob(2, key_blob(range->last))}) {
        if (!bound) {
            return std::unexpected{bound.error()};
        }
    }
    std::vector<spatial::CellKey> keys;
    while (true) {
        auto row = within->step();
        if (!row) {
            return std::unexpected{std::move(row.error())};
        }
        if (!*row) {
            return keys;
        }
        auto blob = within->column_blob(0);
        if (!blob) {
            return std::unexpected{std::move(blob.error())};
        }
        auto key = key_from_blob(*blob);
        if (!key) {
            return std::unexpected{std::move(key.error())};
        }
        keys.push_back(*key);
    }
}

namespace {

bool intersects(const spatial::WorldBox& a, const spatial::WorldBox& b) noexcept {
    return a.min.x < b.max.x && b.min.x < a.max.x && a.min.y < b.max.y && b.min.y < a.max.y &&
           a.min.z < b.max.z && b.min.z < a.max.z;
}

// The cells an edit is indexed under: the deepest chunk depth at which its bounds span at most two
// cells per axis, so an edit of any size takes at most eight rows.
std::optional<spatial::CellSpan> index_span(const terrain::ChunkLayout& layout,
                                            const spatial::WorldBox& bounds) {
    for (int depth = layout.finest_depth(); depth >= 0; --depth) {
        auto span = layout.frame().overlapping(bounds, static_cast<std::uint8_t>(depth));
        if (!span) {
            return std::nullopt;
        }
        if (span->widest() <= 2) {
            return span;
        }
    }
    return std::nullopt;
}

std::int64_t now_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(system_clock::now().time_since_epoch()).count();
}

constexpr std::uint64_t max_sequence = std::numeric_limits<std::int64_t>::max();

} // namespace

Result<std::int64_t> TerrainStore::Impl::insert_edit(const EditRequest& edit) {
    const auto& b = edit.bounds;
    if (b.min.x >= b.max.x || b.min.y >= b.max.y || b.min.z >= b.max.z) {
        return make_error(ErrorCode::InvalidArgument, "edit bounds are empty");
    }
    if (edit.payload.size() > max_edit_payload) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("edit payload of {} bytes exceeds {}", edit.payload.size(),
                                      max_edit_payload));
    }
    const auto span = index_span(layout, b);
    if (!span) {
        return make_error(ErrorCode::OutOfRange, "edit bounds lie outside the planet's octree");
    }
    if (edit.author > max_sequence) {
        return make_error(ErrorCode::OutOfRange, "author id does not fit the store");
    }
    {
        const Using insert{statements.insert_edit};
        for (const auto& bound :
             {insert->bind_int(1, now_ms()),
              insert->bind_int(2, static_cast<std::int64_t>(edit.author)),
              insert->bind_int(3, edit.kind), insert->bind_int(4, b.min.x),
              insert->bind_int(5, b.min.y), insert->bind_int(6, b.min.z),
              insert->bind_int(7, b.max.x), insert->bind_int(8, b.max.y),
              insert->bind_int(9, b.max.z), insert->bind_blob(10, edit.payload)}) {
            if (!bound) {
                return std::unexpected{bound.error()};
            }
        }
        if (auto ran = insert->run(); !ran) {
            return std::unexpected{std::move(ran.error())};
        }
    }
    const std::int64_t sequence = db.last_insert_rowid();
    for (const auto cell : span->keys()) {
        const Using index{statements.insert_edit_cell};
        for (const auto& bound :
             {index->bind_blob(1, key_blob(cell.bits())), index->bind_int(2, sequence)}) {
            if (!bound) {
                return std::unexpected{bound.error()};
            }
        }
        if (auto ran = index->run(); !ran) {
            return std::unexpected{std::move(ran.error())};
        }
    }
    log::debug(channel(), "edit {} kind {} by {} indexed under {} cells at depth {}", sequence,
               edit.kind, edit.author, span->keys().size(), span->depth);
    return sequence;
}

Result<std::uint64_t> TerrainStore::append_edit(const EditRequest& edit) {
    auto sequences = commit(Batch{.edits = {edit}, .data = {}});
    if (!sequences) {
        return std::unexpected{std::move(sequences.error())};
    }
    return sequences->front();
}

Result<std::vector<std::uint64_t>> TerrainStore::commit(const Batch& batch) {
    for (const auto& datum : batch.data) {
        if (auto valid = check_data_name(datum.name); !valid) {
            return std::unexpected{std::move(valid.error())};
        }
    }
    const std::scoped_lock lock{impl_->mutex};
    auto tx = sqlite::Transaction::begin(impl_->db);
    if (!tx) {
        return std::unexpected{std::move(tx.error())};
    }
    for (const auto& datum : batch.data) {
        if (auto put = impl_->put_data(datum.name, datum.data); !put) {
            return std::unexpected{std::move(put.error())};
        }
    }
    std::vector<std::uint64_t> sequences;
    sequences.reserve(batch.edits.size());
    for (const auto& edit : batch.edits) {
        auto sequence = impl_->insert_edit(edit);
        if (!sequence) {
            return std::unexpected{std::move(sequence.error())};
        }
        sequences.push_back(static_cast<std::uint64_t>(*sequence));
    }
    if (auto committed = tx->commit(); !committed) {
        return std::unexpected{std::move(committed.error())};
    }
    return sequences;
}

namespace {

Result<std::optional<EditRecord>> read_edit(sqlite::Statement& statement, std::uint64_t sequence) {
    if (sequence == 0 || sequence > max_sequence) {
        return std::nullopt;
    }
    const Using get{statement};
    if (auto bound = get->bind_int(1, static_cast<std::int64_t>(sequence)); !bound) {
        return std::unexpected{std::move(bound.error())};
    }
    auto row = get->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return std::nullopt;
    }
    std::array<std::int64_t, 9> v{};
    for (std::size_t i = 0; i < v.size(); ++i) {
        auto value = get->column_int(static_cast<int>(i));
        if (!value) {
            return std::unexpected{std::move(value.error())};
        }
        v.at(i) = *value;
    }
    auto payload = get->column_blob(9);
    if (!payload) {
        return std::unexpected{std::move(payload.error())};
    }
    const auto [recorded_at, author, kind, x0, y0, z0, x1, y1, z1] = v;
    if (author < 0 || !std::in_range<std::uint16_t>(kind)) {
        return make_error(ErrorCode::Corrupt,
                          std::format("edit {} has impossible fields", sequence));
    }
    return EditRecord{
        .sequence = sequence,
        .recorded_at_ms = recorded_at,
        .author = static_cast<std::uint64_t>(author),
        .kind = static_cast<std::uint16_t>(kind),
        .bounds = {.min = {.x = x0, .y = y0, .z = z0}, .max = {.x = x1, .y = y1, .z = z1}},
        .payload = std::move(*payload)};
}

// The header in the statement's row: sequence, kind, then the bounds' corners.
Result<EditHeader> read_header(sqlite::Statement& row) {
    std::array<std::int64_t, 8> v{};
    for (std::size_t i = 0; i < v.size(); ++i) {
        auto value = row.column_int(static_cast<int>(i));
        if (!value) {
            return std::unexpected{std::move(value.error())};
        }
        v.at(i) = *value;
    }
    const auto [sequence, kind, x0, y0, z0, x1, y1, z1] = v;
    if (sequence <= 0 || !std::in_range<std::uint16_t>(kind)) {
        return make_error(ErrorCode::Corrupt,
                          std::format("edit {} has impossible fields", sequence));
    }
    return EditHeader{
        .sequence = static_cast<std::uint64_t>(sequence),
        .kind = static_cast<std::uint16_t>(kind),
        .bounds = {.min = {.x = x0, .y = y0, .z = z0}, .max = {.x = x1, .y = y1, .z = z1}}};
}

// Headers of the edits after `after` indexed under any cell in `ranges` whose bounds intersect
// `region`, by sequence.
Result<std::map<std::uint64_t, EditHeader>> indexed_after(sqlite::Statement& statement,
                                                          std::span<const spatial::KeyRange> ranges,
                                                          const spatial::WorldBox& region,
                                                          std::int64_t after) {
    std::map<std::uint64_t, EditHeader> headers;
    for (const auto& range : ranges) {
        const Using find{statement};
        for (const auto& bound :
             {find->bind_blob(1, key_blob(range.first)), find->bind_blob(2, key_blob(range.last)),
              find->bind_int(3, after)}) {
            if (!bound) {
                return std::unexpected{bound.error()};
            }
        }
        while (true) {
            auto row = find->step();
            if (!row) {
                return std::unexpected{std::move(row.error())};
            }
            if (!*row) {
                break;
            }
            auto header = read_header(*find);
            if (!header) {
                return std::unexpected{std::move(header.error())};
            }
            // Index cells are coarser than the bounds: keep only edits that really reach.
            if (intersects(header->bounds, region)) {
                headers.emplace(header->sequence, *header);
            }
        }
    }
    return headers;
}

} // namespace

Result<std::optional<EditRecord>> TerrainStore::get_edit(std::uint64_t sequence) {
    const std::scoped_lock lock{impl_->mutex};
    return read_edit(impl_->statements.get_edit, sequence);
}

Result<std::vector<EditHeader>>
TerrainStore::Impl::headers_reaching(std::span<const spatial::CellKey> cells,
                                     const spatial::WorldBox& region,
                                     std::uint64_t after_sequence) {
    const auto after = static_cast<std::int64_t>(std::min(after_sequence, max_sequence));

    // An edit reaching a cell is indexed under one of its ancestors (or the cell itself), which
    // are single keys, or under its descendants, which are one range per depth.
    std::vector<spatial::KeyRange> ranges;
    for (const spatial::CellKey cell : cells) {
        for (std::uint8_t depth = 0; depth <= cell.depth(); ++depth) {
            const auto bits = cell.ancestor(depth).value_or(cell).bits();
            ranges.push_back({.first = bits, .last = bits});
        }
        for (auto depth = static_cast<std::uint8_t>(cell.depth() + 1);
             depth <= layout.finest_depth(); ++depth) {
            const auto range = cell.descendants(depth);
            WS_ASSERT(range.has_value(), "cell descendants above the finest depth");
            ranges.push_back({.first = range->first, .last = range->last});
        }
    }
    std::ranges::sort(ranges, [](const spatial::KeyRange& a, const spatial::KeyRange& b) {
        return std::tie(a.first, a.last) < std::tie(b.first, b.last);
    });
    const auto [first, last] =
        std::ranges::unique(ranges, [](const spatial::KeyRange& a, const spatial::KeyRange& b) {
            return a.first == b.first && a.last == b.last;
        });
    ranges.erase(first, last);

    auto headers = indexed_after(statements.headers_in_cells, ranges, region, after);
    if (!headers) {
        return std::unexpected{std::move(headers.error())};
    }
    std::vector<EditHeader> out;
    out.reserve(headers->size());
    for (auto& [sequence, header] : *headers) {
        out.push_back(header);
    }
    return out;
}

Result<std::vector<EditRecord>>
TerrainStore::Impl::read_edits(std::span<const EditHeader> headers) {
    std::vector<EditRecord> edits;
    edits.reserve(headers.size());
    for (const EditHeader& header : headers) {
        auto edit = read_edit(statements.get_edit, header.sequence);
        if (!edit) {
            return std::unexpected{std::move(edit.error())};
        }
        if (!edit->has_value()) {
            return make_error(ErrorCode::Corrupt,
                              std::format("edit {} is indexed but missing", header.sequence));
        }
        edits.push_back(std::move(**edit));
    }
    return edits;
}

Result<std::vector<EditRecord>> TerrainStore::edits_affecting(spatial::CellKey chunk,
                                                              std::uint64_t after_sequence) {
    const std::scoped_lock lock{impl_->mutex};
    if (!impl_->layout.is_chunk(chunk)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{} is finer than any chunk", chunk.to_string()));
    }
    const std::array cells{chunk};
    auto headers =
        impl_->headers_reaching(cells, impl_->layout.frame().bounds(chunk), after_sequence);
    if (!headers) {
        return std::unexpected{std::move(headers.error())};
    }
    return impl_->read_edits(*headers);
}

Result<std::vector<EditRecord>> TerrainStore::edits_overlapping(const spatial::WorldBox& region,
                                                                std::uint64_t after_sequence) {
    const std::scoped_lock lock{impl_->mutex};
    const auto span = index_span(impl_->layout, region);
    if (!span) {
        return std::vector<EditRecord>{};
    }
    auto headers = impl_->headers_reaching(span->keys(), region, after_sequence);
    if (!headers) {
        return std::unexpected{std::move(headers.error())};
    }
    return impl_->read_edits(*headers);
}

Result<std::vector<EditHeader>>
TerrainStore::edit_headers_overlapping(const spatial::WorldBox& region,
                                       std::uint64_t after_sequence) {
    const std::scoped_lock lock{impl_->mutex};
    const auto span = index_span(impl_->layout, region);
    if (!span) {
        return std::vector<EditHeader>{};
    }
    return impl_->headers_reaching(span->keys(), region, after_sequence);
}

Result<std::uint64_t> TerrainStore::latest_edit_sequence() {
    const std::scoped_lock lock{impl_->mutex};
    // sqlite_sequence keeps the highest sequence ever issued, even after deletions.
    auto latest = query_int(
        impl_->db, "SELECT coalesce(max(seq), 0) FROM sqlite_sequence WHERE name = 'edits'");
    if (!latest) {
        return std::unexpected{std::move(latest.error())};
    }
    if (*latest < 0) {
        return make_error(ErrorCode::Corrupt, "negative edit sequence");
    }
    return static_cast<std::uint64_t>(*latest);
}

Status TerrainStore::Impl::put_data(std::string_view name, std::span<const std::byte> data) {
    const Using put{statements.put_data};
    if (auto bound = put->bind_text(1, name); !bound) {
        return bound;
    }
    if (auto bound = put->bind_blob(2, data); !bound) {
        return bound;
    }
    if (auto ran = put->run(); !ran) {
        return ran;
    }
    log::debug(channel(), "planet data '{}' stored, {} bytes", name, data.size());
    return {};
}

Status TerrainStore::put_planet_data(std::string_view name, std::span<const std::byte> data) {
    if (auto valid = check_data_name(name); !valid) {
        return valid;
    }
    const std::scoped_lock lock{impl_->mutex};
    return impl_->put_data(name, data);
}

Result<std::optional<std::vector<std::byte>>> TerrainStore::get_planet_data(std::string_view name) {
    if (auto valid = check_data_name(name); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    const std::scoped_lock lock{impl_->mutex};
    const Using get{impl_->statements.get_data};
    if (auto bound = get->bind_text(1, name); !bound) {
        return std::unexpected{std::move(bound.error())};
    }
    auto row = get->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return std::nullopt;
    }
    auto data = get->column_blob(0);
    if (!data) {
        return std::unexpected{std::move(data.error())};
    }
    return std::optional{std::move(*data)};
}

Status TerrainStore::put_patch(const StoredPatch& patch) {
    if (!impl_->planet.frame.accepts(patch.key)) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("{} is finer than the planet's leaves", patch.key.to_string()));
    }
    if (patch.edit_sequence >
        static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
        return make_error(ErrorCode::OutOfRange, "edit sequence does not fit the store");
    }
    const std::scoped_lock lock{impl_->mutex};
    const Using put{impl_->statements.put_patch};
    for (const auto& bound : {put->bind_blob(1, key_blob(patch.key.bits())),
                              put->bind_int(2, std::bit_cast<std::int64_t>(patch.recipe)),
                              put->bind_int(3, static_cast<std::int64_t>(patch.edit_sequence)),
                              put->bind_blob(4, patch.data)}) {
        if (!bound) {
            return bound;
        }
    }
    return put->run();
}

Result<std::optional<StoredPatch>> TerrainStore::get_patch(spatial::CellKey key) {
    const std::scoped_lock lock{impl_->mutex};
    const Using get{impl_->statements.get_patch};
    if (auto bound = get->bind_blob(1, key_blob(key.bits())); !bound) {
        return std::unexpected{std::move(bound.error())};
    }
    auto row = get->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return std::nullopt;
    }
    auto recipe = get->column_int(0);
    auto sequence = get->column_int(1);
    auto data = get->column_blob(2);
    for (const auto* column : {&recipe, &sequence}) {
        if (!*column) {
            return std::unexpected{column->error()};
        }
    }
    if (!data) {
        return std::unexpected{std::move(data.error())};
    }
    if (*sequence < 0) {
        return make_error(ErrorCode::Corrupt, std::format("stored patch {} has edit sequence {}",
                                                          key.to_string(), *sequence));
    }
    return std::optional{StoredPatch{.key = key,
                                     .recipe = std::bit_cast<std::uint64_t>(*recipe),
                                     .edit_sequence = static_cast<std::uint64_t>(*sequence),
                                     .data = std::move(*data)}};
}

Result<bool> TerrainStore::erase_patch(spatial::CellKey key) {
    const std::scoped_lock lock{impl_->mutex};
    const Using erase{impl_->statements.erase_patch};
    if (auto bound = erase->bind_blob(1, key_blob(key.bits())); !bound) {
        return std::unexpected{std::move(bound.error())};
    }
    if (auto ran = erase->run(); !ran) {
        return std::unexpected{std::move(ran.error())};
    }
    return impl_->db.changes() > 0;
}

Status TerrainStore::put_lod_group(const StoredLodGroup& group) {
    return put_lod_groups(std::span{&group, 1});
}

Status TerrainStore::put_lod_groups(std::span<const StoredLodGroup> groups) {
    for (const StoredLodGroup& group : groups) {
        if (group.edit_sequence >
            static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max())) {
            return make_error(ErrorCode::OutOfRange, "edit sequence does not fit the store");
        }
    }
    const std::scoped_lock lock{impl_->mutex};
    auto tx = sqlite::Transaction::begin(impl_->db);
    if (!tx) {
        return std::unexpected{std::move(tx.error())};
    }
    for (const StoredLodGroup& group : groups) {
        const Using put{impl_->statements.put_lod};
        for (const auto& bound : {put->bind_int(1, static_cast<std::int64_t>(group.level)),
                                  put->bind_int(2, group.cell[0]), put->bind_int(3, group.cell[1]),
                                  put->bind_int(4, group.cell[2]),
                                  put->bind_int(5, std::bit_cast<std::int64_t>(group.recipe)),
                                  put->bind_int(6, static_cast<std::int64_t>(group.edit_sequence)),
                                  put->bind_blob(7, group.data)}) {
            if (!bound) {
                return bound;
            }
        }
        if (Status ran = put->run(); !ran) {
            return ran;
        }
    }
    return tx->commit();
}

Result<std::optional<StoredLodGroup>>
TerrainStore::get_lod_group(std::uint32_t level, const std::array<std::int64_t, 3>& cell) {
    const std::scoped_lock lock{impl_->mutex};
    const Using get{impl_->statements.get_lod};
    for (const auto& bound :
         {get->bind_int(1, static_cast<std::int64_t>(level)), get->bind_int(2, cell[0]),
          get->bind_int(3, cell[1]), get->bind_int(4, cell[2])}) {
        if (!bound) {
            return std::unexpected{bound.error()};
        }
    }
    auto row = get->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return std::nullopt;
    }
    auto recipe = get->column_int(0);
    auto sequence = get->column_int(1);
    auto data = get->column_blob(2);
    for (const auto* column : {&recipe, &sequence}) {
        if (!*column) {
            return std::unexpected{column->error()};
        }
    }
    if (!data) {
        return std::unexpected{std::move(data.error())};
    }
    if (*sequence < 0) {
        return make_error(
            ErrorCode::Corrupt,
            std::format("stored level {} group has edit sequence {}", level, *sequence));
    }
    return std::optional{StoredLodGroup{.level = level,
                                        .cell = cell,
                                        .recipe = std::bit_cast<std::uint64_t>(*recipe),
                                        .edit_sequence = static_cast<std::uint64_t>(*sequence),
                                        .data = std::move(*data)}};
}

Result<StoreStats> TerrainStore::stats() {
    const std::scoped_lock lock{impl_->mutex};
    auto version = impl_->db.user_version();
    auto chunks = query_int(impl_->db, "SELECT count(*) FROM chunks");
    auto edits = query_int(impl_->db, "SELECT count(*) FROM edits");
    auto patches = query_int(impl_->db, "SELECT count(*) FROM patches");
    auto pages = query_int(impl_->db, "PRAGMA page_count");
    auto page_size = query_int(impl_->db, "PRAGMA page_size");
    for (const auto* each : {&version, &chunks, &edits, &patches, &pages, &page_size}) {
        if (!*each) {
            return std::unexpected{each->error()};
        }
    }
    return StoreStats{.schema_version = *version,
                      .chunk_count = *chunks,
                      .edit_count = *edits,
                      .patch_count = *patches,
                      .database_bytes = *pages * *page_size};
}

std::string TerrainStore::describe() {
    auto s = stats();
    if (!s) {
        return std::format("terrain store (stats unavailable: {})", s.error().describe());
    }
    return std::format(
        "terrain store schema v{}, {} chunks, {} patches, {} edits, {} bytes; {}, seed {:#018x}",
        s->schema_version, s->chunk_count, s->patch_count, s->edit_count, s->database_bytes,
        impl_->planet.frame.describe(), impl_->planet.seed);
}

} // namespace ws::terrain_store
