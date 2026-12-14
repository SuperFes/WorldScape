#include <ws/terrain_store/terrain_store.hpp>

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/sqlite/sqlite.hpp>
#include <ws/terrain/chunk_codec.hpp>

#include <array>
#include <bit>
#include <format>
#include <limits>
#include <mutex>
#include <string_view>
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
constexpr std::array<std::string_view, 1> migrations{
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

private:
    sqlite::Statement& statement_;
};

struct Statements {
    sqlite::Statement put;
    sqlite::Statement get;
    sqlite::Statement erase;
    sqlite::Statement within;
    sqlite::Statement count;

    static Result<Statements> prepare(sqlite::Database& db) {
        auto put = db.prepare(
            "INSERT INTO chunks (key, generator, edit_sequence, data) VALUES (?1, ?2, ?3, ?4) "
            "ON CONFLICT (key) DO UPDATE SET generator = excluded.generator, "
            "edit_sequence = excluded.edit_sequence, data = excluded.data");
        auto get = db.prepare("SELECT generator, edit_sequence, data FROM chunks WHERE key = ?1");
        auto erase = db.prepare("DELETE FROM chunks WHERE key = ?1");
        auto within = db.prepare("SELECT key FROM chunks WHERE key BETWEEN ?1 AND ?2 ORDER BY key");
        auto count = db.prepare("SELECT count(*) FROM chunks");
        for (const auto* each : {&put, &get, &erase, &within, &count}) {
            if (!*each) {
                return std::unexpected{each->error()};
            }
        }
        return Statements{.put = std::move(*put),
                          .get = std::move(*get),
                          .erase = std::move(*erase),
                          .within = std::move(*within),
                          .count = std::move(*count)};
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
    explicit Impl(Parts parts) noexcept
        : db{std::move(parts.db)}, statements{std::move(parts.statements)},
          codec{std::move(parts.codec)}, planet{parts.planet}, layout{parts.layout} {}

    std::mutex mutex;
    sqlite::Database db;
    Statements statements;
    terrain::ChunkCodec codec;
    PlanetIdentity planet;
    terrain::ChunkLayout layout;

    Status put(const terrain::Chunk& chunk);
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
    return TerrainStore{std::make_unique<Impl>(std::move(*parts))};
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
    return TerrainStore{std::make_unique<Impl>(std::move(*parts))};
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
    return TerrainStore{std::make_unique<Impl>(std::move(*parts))};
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

Result<StoreStats> TerrainStore::stats() {
    const std::scoped_lock lock{impl_->mutex};
    auto version = impl_->db.user_version();
    auto pages = query_int(impl_->db, "PRAGMA page_count");
    auto page_size = query_int(impl_->db, "PRAGMA page_size");
    const Using count{impl_->statements.count};
    auto row = count->step();
    for (const auto* each : {&version, &pages, &page_size}) {
        if (!*each) {
            return std::unexpected{each->error()};
        }
    }
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    auto chunks = *row ? count->column_int(0) : Result<std::int64_t>{0};
    if (!chunks) {
        return std::unexpected{std::move(chunks.error())};
    }
    return StoreStats{
        .schema_version = *version, .chunk_count = *chunks, .database_bytes = *pages * *page_size};
}

std::string TerrainStore::describe() {
    auto s = stats();
    if (!s) {
        return std::format("terrain store (stats unavailable: {})", s.error().describe());
    }
    return std::format("terrain store schema v{}, {} chunks, {} bytes; {}, seed {:#018x}",
                       s->schema_version, s->chunk_count, s->database_bytes,
                       impl_->planet.frame.describe(), impl_->planet.seed);
}

} // namespace ws::terrain_store
