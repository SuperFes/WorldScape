#include <ws/sqlite/sqlite.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <filesystem>
#include <format>
#include <fstream>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

using ws::testing::unwrap;

namespace {

ws::sqlite::Database memory_db() {
    auto db = unwrap(ws::sqlite::Database::open_memory());
    REQUIRE(db.execute("CREATE TABLE t (id INTEGER PRIMARY KEY, name TEXT UNIQUE, score REAL, "
                       "data BLOB)"));
    return db;
}

std::vector<std::byte> blob(std::initializer_list<std::uint8_t> values) {
    std::vector<std::byte> out;
    out.reserve(values.size());
    for (const auto v : values) {
        out.push_back(static_cast<std::byte>(v));
    }
    return out;
}

// A directory removed again when the test ends. Named per test, since ctest runs tests in parallel.
class TempDir {
public:
    explicit TempDir(std::string_view name)
        : path_{std::filesystem::temp_directory_path() / std::format("ws_sqlite_{}", name)} {
        std::filesystem::remove_all(path_);
        std::filesystem::create_directories(path_);
    }
    TempDir(const TempDir&) = delete;
    TempDir& operator=(const TempDir&) = delete;
    TempDir(TempDir&&) = delete;
    TempDir& operator=(TempDir&&) = delete;
    ~TempDir() {
        std::error_code ignored;
        std::filesystem::remove_all(path_, ignored);
    }
    [[nodiscard]] const std::filesystem::path& path() const { return path_; }

private:
    std::filesystem::path path_;
};

} // namespace

TEST_CASE("sqlite binds and reads every column type", "[sqlite]") {
    auto db = memory_db();
    auto insert = unwrap(db.prepare("INSERT INTO t (name, score, data) VALUES (?1, ?2, ?3)"));
    REQUIRE(insert.bind_text(1, "ridge"));
    REQUIRE(insert.bind_real(2, 2.5));
    REQUIRE(insert.bind_blob(3, blob({0x00, 0xFF, 0x7F})));
    REQUIRE(insert.run());
    CHECK(db.last_insert_rowid() == 1);
    CHECK(db.changes() == 1);

    auto select = unwrap(db.prepare("SELECT id, name, score, data FROM t"));
    REQUIRE(unwrap(select.step()));
    CHECK(select.column_count() == 4);
    CHECK(unwrap(select.column_int(0)) == 1);
    CHECK(unwrap(select.column_text(1)) == "ridge");
    CHECK(unwrap(select.column_real(2)) == 2.5);
    CHECK(unwrap(select.column_blob(3)) == blob({0x00, 0xFF, 0x7F}));
    CHECK_FALSE(unwrap(select.step()));
}

TEST_CASE("sqlite keeps empty text and blobs distinct from NULL", "[sqlite]") {
    auto db = memory_db();
    auto insert = unwrap(db.prepare("INSERT INTO t (name, data) VALUES (?1, ?2)"));
    REQUIRE(insert.bind_text(1, ""));
    REQUIRE(insert.bind_blob(2, {}));
    REQUIRE(insert.run());

    auto select = unwrap(db.prepare("SELECT name, data, score FROM t"));
    REQUIRE(unwrap(select.step()));
    CHECK(select.column_type(0) == ws::sqlite::ColumnType::Text);
    CHECK(unwrap(select.column_text(0)).empty());
    CHECK(select.column_type(1) == ws::sqlite::ColumnType::Blob);
    CHECK(unwrap(select.column_blob(1)).empty());
    CHECK(select.column_type(2) == ws::sqlite::ColumnType::Null);
}

TEST_CASE("sqlite reports a column of the wrong type as corrupt", "[sqlite]") {
    auto db = memory_db();
    REQUIRE(db.execute("INSERT INTO t (name) VALUES ('x')"));
    auto select = unwrap(db.prepare("SELECT name, data FROM t"));
    REQUIRE(unwrap(select.step()));
    auto as_int = select.column_int(0);
    REQUIRE_FALSE(as_int);
    CHECK(as_int.error().code == ws::ErrorCode::Corrupt);
    CHECK_FALSE(select.column_blob(1));
}

TEST_CASE("sqlite maps failures to error codes", "[sqlite]") {
    auto db = memory_db();
    REQUIRE(db.execute("INSERT INTO t (name) VALUES ('dup')"));

    auto again = db.execute("INSERT INTO t (name) VALUES ('dup')");
    REQUIRE_FALSE(again);
    CHECK(again.error().code == ws::ErrorCode::AlreadyExists);

    auto syntax = db.prepare("SELEKT 1");
    REQUIRE_FALSE(syntax);
    CHECK(syntax.error().code == ws::ErrorCode::Parse);

    auto statement = unwrap(db.prepare("SELECT ?1"));
    auto range = statement.bind_int(2, 1);
    REQUIRE_FALSE(range);
    CHECK(range.error().code == ws::ErrorCode::OutOfRange);
}

TEST_CASE("sqlite prepare takes exactly one statement", "[sqlite]") {
    auto db = memory_db();
    CHECK_FALSE(db.prepare("SELECT 1; SELECT 2"));
    CHECK_FALSE(db.prepare("  -- nothing here"));
    CHECK(db.prepare("SELECT 1;  "));
}

TEST_CASE("sqlite execute runs several statements", "[sqlite]") {
    auto db = memory_db();
    REQUIRE(db.execute("INSERT INTO t (name) VALUES ('a');\n-- comment\nINSERT INTO t (name) "
                       "VALUES ('b');  "));
    auto count = unwrap(db.prepare("SELECT count(*) FROM t"));
    REQUIRE(unwrap(count.step()));
    CHECK(unwrap(count.column_int(0)) == 2);
}

TEST_CASE("sqlite statements can be reset and rerun", "[sqlite]") {
    auto db = memory_db();
    auto insert = unwrap(db.prepare("INSERT INTO t (name) VALUES (?1)"));
    for (const auto* name : {"a", "b", "c"}) {
        REQUIRE(insert.bind_text(1, name));
        REQUIRE(insert.run());
        insert.reset();
    }
    // Reset clears bindings, so an unbound parameter is NULL again.
    REQUIRE(insert.run());

    auto nulls = unwrap(db.prepare("SELECT count(*) FROM t WHERE name IS NULL"));
    REQUIRE(unwrap(nulls.step()));
    CHECK(unwrap(nulls.column_int(0)) == 1);
}

TEST_CASE("sqlite transactions commit or roll back", "[sqlite]") {
    auto db = memory_db();
    auto count = [&db] {
        auto statement = unwrap(db.prepare("SELECT count(*) FROM t"));
        REQUIRE(unwrap(statement.step()));
        return unwrap(statement.column_int(0));
    };

    {
        auto tx = unwrap(ws::sqlite::Transaction::begin(db));
        REQUIRE(db.execute("INSERT INTO t (name) VALUES ('kept')"));
        REQUIRE(tx.commit());
    }
    CHECK(count() == 1);

    {
        auto tx = unwrap(ws::sqlite::Transaction::begin(db));
        REQUIRE(db.execute("INSERT INTO t (name) VALUES ('dropped')"));
    }
    CHECK(count() == 1);

    {
        auto tx = unwrap(ws::sqlite::Transaction::begin(db));
        auto moved = std::move(tx);
        REQUIRE(db.execute("INSERT INTO t (name) VALUES ('moved')"));
        REQUIRE(moved.commit());
    }
    CHECK(count() == 2);
}

TEST_CASE("sqlite statements keep their connection alive", "[sqlite]") {
    std::optional<ws::sqlite::Statement> statement;
    {
        auto db = memory_db();
        REQUIRE(db.execute("INSERT INTO t (name) VALUES ('survivor')"));
        statement = unwrap(db.prepare("SELECT name FROM t"));
    }
    REQUIRE(statement.has_value());
    auto& select = statement.value();
    REQUIRE(unwrap(select.step()));
    CHECK(unwrap(select.column_text(0)) == "survivor");
}

TEST_CASE("sqlite user_version round-trips", "[sqlite]") {
    auto db = memory_db();
    CHECK(unwrap(db.user_version()) == 0);
    REQUIRE(db.set_user_version(7));
    CHECK(unwrap(db.user_version()) == 7);
}

TEST_CASE("sqlite file databases persist and respect open modes", "[sqlite]") {
    const TempDir dir{"persist"};
    const auto file = dir.path() / "world.db";

    auto missing = ws::sqlite::Database::open(file, {.mode = ws::sqlite::OpenMode::ReadWrite});
    REQUIRE_FALSE(missing);
    CHECK(missing.error().code == ws::ErrorCode::Io);

    {
        auto db = unwrap(ws::sqlite::Database::open(file));
        REQUIRE(db.execute("CREATE TABLE kv (k TEXT PRIMARY KEY, v INTEGER)"));
        REQUIRE(db.execute("INSERT INTO kv VALUES ('answer', 42)"));
    }

    auto reader =
        unwrap(ws::sqlite::Database::open(file, {.mode = ws::sqlite::OpenMode::ReadOnly}));
    auto select = unwrap(reader.prepare("SELECT v FROM kv WHERE k = 'answer'"));
    REQUIRE(unwrap(select.step()));
    CHECK(unwrap(select.column_int(0)) == 42);

    auto write = reader.execute("INSERT INTO kv VALUES ('nope', 0)");
    REQUIRE_FALSE(write);
    CHECK(write.error().code == ws::ErrorCode::Io);
}

TEST_CASE("sqlite reports a file that is not a database as corrupt", "[sqlite]") {
    const TempDir dir{"junk"};
    const auto file = dir.path() / "junk.db";
    {
        std::ofstream out{file, std::ios::binary};
        out << std::string(4096, 'x');
    }
    auto db = ws::sqlite::Database::open(file);
    // SQLite reads the header lazily, so the failure surfaces at open or at first use.
    const auto error =
        db ? db->execute("SELECT * FROM sqlite_master") : ws::Status{std::unexpected{db.error()}};
    REQUIRE_FALSE(error);
    CHECK(error.error().code == ws::ErrorCode::Corrupt);
}
