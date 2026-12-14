#include <ws/sqlite/sqlite.hpp>

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/core/unsafe.hpp>

#include <sqlite3.h>

#include <format>
#include <limits>
#include <source_location>

namespace ws::sqlite {

namespace detail {

struct Connection {
    explicit Connection(sqlite3* opened) noexcept : handle{opened} {}
    Connection(const Connection&) = delete;
    Connection& operator=(const Connection&) = delete;
    Connection(Connection&&) = delete;
    Connection& operator=(Connection&&) = delete;
    ~Connection() { sqlite3_close_v2(handle); }

    sqlite3* handle;
};

void Finalize::operator()(sqlite3_stmt* statement) const noexcept {
    sqlite3_finalize(statement);
}

} // namespace detail

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("sqlite");
    return id;
}

ErrorCode classify(int code) noexcept {
    switch (code) {
    case SQLITE_CONSTRAINT_PRIMARYKEY:
    case SQLITE_CONSTRAINT_UNIQUE:
        return ErrorCode::AlreadyExists;
    default:
        break;
    }
    switch (code & 0xFF) {
    case SQLITE_BUSY:
    case SQLITE_LOCKED:
        return ErrorCode::Busy;
    case SQLITE_CORRUPT:
    case SQLITE_NOTADB:
        return ErrorCode::Corrupt;
    case SQLITE_CANTOPEN:
    case SQLITE_IOERR:
    case SQLITE_FULL:
    case SQLITE_READONLY:
    case SQLITE_PERM:
        return ErrorCode::Io;
    case SQLITE_CONSTRAINT:
    case SQLITE_MISMATCH:
        return ErrorCode::InvalidArgument;
    case SQLITE_RANGE:
    case SQLITE_TOOBIG:
        return ErrorCode::OutOfRange;
    case SQLITE_ERROR:
        return ErrorCode::Parse;
    default:
        return ErrorCode::Unknown;
    }
}

std::unexpected<Error> failure(int code, sqlite3* handle, std::string_view doing,
                               std::source_location where = std::source_location::current()) {
    // The connection's message describes the latest failure, so it is only used when it matches.
    const bool current = handle != nullptr && sqlite3_extended_errcode(handle) == code;
    const std::string detail = current ? std::string{sqlite3_errmsg(handle)} : std::string{};
    return make_error(classify(code),
                      std::format("sqlite {} ({}){}{} while {}", sqlite3_errstr(code), code,
                                  detail.empty() ? "" : ": ", detail, doing),
                      where);
}

// SQLite's own sentinel meaning "copy the value now". The cast lives inside its macro.
sqlite3_destructor_type transient() noexcept {
#if defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wold-style-cast"
#endif
    return SQLITE_TRANSIENT; // NOLINT(cppcoreguidelines-pro-type-cstyle-cast,performance-no-int-to-ptr)
#if defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
}

// SQLite reads lengths as int, and a longer argument would be silently truncated.
Result<int> sql_length(std::string_view sql) {
    if (sql.size() > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return make_error(ErrorCode::OutOfRange, "SQL text is too long");
    }
    return static_cast<int>(sql.size());
}

struct Compiled {
    // Null when the text held only whitespace or comments.
    std::unique_ptr<sqlite3_stmt, detail::Finalize> statement;
    // The text after the compiled statement.
    std::string_view rest;
};

Result<Compiled> compile(sqlite3* handle, std::string_view sql, unsigned int flags) {
    auto length = sql_length(sql);
    if (!length) {
        return std::unexpected{std::move(length.error())};
    }
    sqlite3_stmt* raw = nullptr;
    const char* tail = nullptr;
    // SQLite is given the length, so the text needs no terminator.
    // NOLINTNEXTLINE(bugprone-suspicious-stringview-data-usage)
    const int code = sqlite3_prepare_v3(handle, sql.data(), *length, flags, &raw, &tail);
    Compiled compiled{.statement = std::unique_ptr<sqlite3_stmt, detail::Finalize>{raw},
                      .rest = {}};
    if (code != SQLITE_OK) {
        return failure(code, handle, std::format("preparing '{}'", sql));
    }
    WS_UNSAFE_BUFFER_BEGIN
    const auto consumed = static_cast<std::size_t>(tail - sql.data());
    WS_UNSAFE_BUFFER_END
    compiled.rest = sql.substr(consumed);
    return compiled;
}

std::string utf8_path(const std::filesystem::path& file) {
    const std::u8string encoded = file.u8string();
    std::string out;
    out.reserve(encoded.size());
    for (const char8_t c : encoded) {
        out.push_back(static_cast<char>(c));
    }
    return out;
}

int open_flags(OpenMode mode) noexcept {
    // Serialized: a misused connection is a lock wait, never a data race.
    const int common = SQLITE_OPEN_FULLMUTEX | SQLITE_OPEN_EXRESCODE;
    switch (mode) {
    case OpenMode::ReadOnly:
        return common | SQLITE_OPEN_READONLY;
    case OpenMode::ReadWrite:
        return common | SQLITE_OPEN_READWRITE;
    case OpenMode::Create:
        return common | SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE;
    }
    return common | SQLITE_OPEN_READONLY;
}

} // namespace

Result<Database> Database::open(const std::filesystem::path& file, const OpenOptions& options) {
    const std::string name = utf8_path(file);
    sqlite3* raw = nullptr;
    const int code = sqlite3_open_v2(name.c_str(), &raw, open_flags(options.mode), nullptr);
    // A handle comes back even on failure and must be closed either way.
    auto connection = std::make_shared<detail::Connection>(raw);
    if (code != SQLITE_OK) {
        return failure(code, raw, std::format("opening '{}'", name));
    }
    if (options.busy_timeout.count() < 0 ||
        options.busy_timeout.count() > std::numeric_limits<int>::max()) {
        return make_error(ErrorCode::OutOfRange, "busy timeout must fit in an int of milliseconds");
    }
    sqlite3_busy_timeout(raw, static_cast<int>(options.busy_timeout.count()));
    Database database{std::move(connection)};
    // Foreign keys are off by default for compatibility; schemas from untrusted files must not run
    // functions with side effects.
    if (auto set = database.execute("PRAGMA foreign_keys = ON; PRAGMA trusted_schema = OFF;");
        !set) {
        return std::unexpected{std::move(set.error())};
    }
    log::debug(channel(), "opened '{}'", name);
    return database;
}

Result<Database> Database::open_memory() {
    return open(":memory:");
}

Status Database::execute(std::string_view sql) {
    std::string_view rest = sql;
    while (!rest.empty()) {
        auto compiled = compile(connection_->handle, rest, 0);
        if (!compiled) {
            return std::unexpected{std::move(compiled.error())};
        }
        rest = compiled->rest;
        // Whitespace and comments compile to no statement.
        if (!compiled->statement) {
            continue;
        }
        int step = SQLITE_ROW;
        while (step == SQLITE_ROW) {
            step = sqlite3_step(compiled->statement.get());
        }
        if (step != SQLITE_DONE) {
            return failure(step, connection_->handle, std::format("executing '{}'", sql));
        }
    }
    return {};
}

Result<Statement> Database::prepare(std::string_view sql) {
    auto compiled = compile(connection_->handle, sql, SQLITE_PREPARE_PERSISTENT);
    if (!compiled) {
        return std::unexpected{std::move(compiled.error())};
    }
    if (!compiled->statement) {
        return make_error(ErrorCode::InvalidArgument, std::format("no statement in '{}'", sql));
    }
    auto after = compile(connection_->handle, compiled->rest, 0);
    if (!after) {
        return std::unexpected{std::move(after.error())};
    }
    if (after->statement) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("more than one statement in '{}'", sql));
    }
    return Statement{connection_, std::move(compiled->statement)};
}

std::int64_t Database::last_insert_rowid() const {
    return sqlite3_last_insert_rowid(connection_->handle);
}

std::int64_t Database::changes() const {
    return sqlite3_changes64(connection_->handle);
}

Result<std::int64_t> Database::user_version() {
    auto statement = prepare("PRAGMA user_version");
    if (!statement) {
        return std::unexpected{std::move(statement.error())};
    }
    auto row = statement->step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (!*row) {
        return make_error(ErrorCode::Unknown, "PRAGMA user_version returned no row");
    }
    return statement->column_int(0);
}

Status Database::set_user_version(std::int64_t version) {
    // PRAGMA takes no parameters; the value is an integer, so formatting it cannot inject SQL.
    return execute(std::format("PRAGMA user_version = {}", version));
}

Status Statement::bind_result(int code, int index) const {
    if (code != SQLITE_OK) {
        return failure(code, sqlite3_db_handle(statement_.get()),
                       std::format("binding parameter {}", index));
    }
    return {};
}

Status Statement::bind_int(int index, std::int64_t value) {
    return bind_result(sqlite3_bind_int64(statement_.get(), index, value), index);
}

Status Statement::bind_real(int index, double value) {
    return bind_result(sqlite3_bind_double(statement_.get(), index, value), index);
}

Status Statement::bind_text(int index, std::string_view value) {
    // A null pointer would bind NULL rather than an empty string.
    static constexpr char nothing = '\0';
    const char* data = value.empty() ? &nothing : value.data();
    return bind_result(
        sqlite3_bind_text64(statement_.get(), index, data, value.size(), transient(), SQLITE_UTF8),
        index);
}

Status Statement::bind_blob(int index, std::span<const std::byte> value) {
    if (value.empty()) {
        // A null pointer would bind NULL rather than an empty blob.
        return bind_result(sqlite3_bind_zeroblob(statement_.get(), index, 0), index);
    }
    return bind_result(
        sqlite3_bind_blob64(statement_.get(), index, value.data(), value.size(), transient()),
        index);
}

Status Statement::bind_null(int index) {
    return bind_result(sqlite3_bind_null(statement_.get(), index), index);
}

Result<bool> Statement::step() {
    const int code = sqlite3_step(statement_.get());
    has_row_ = code == SQLITE_ROW;
    if (code == SQLITE_ROW || code == SQLITE_DONE) {
        return has_row_;
    }
    return failure(code, sqlite3_db_handle(statement_.get()),
                   std::format("running '{}'", sqlite3_sql(statement_.get())));
}

Status Statement::run() {
    auto row = step();
    if (!row) {
        return std::unexpected{std::move(row.error())};
    }
    if (*row) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("'{}' returned rows where none were expected",
                                      sqlite3_sql(statement_.get())));
    }
    return {};
}

void Statement::reset() noexcept {
    // reset repeats the last step's error, which step() already reported.
    sqlite3_reset(statement_.get());
    sqlite3_clear_bindings(statement_.get());
    has_row_ = false;
}

int Statement::column_count() const {
    return sqlite3_column_count(statement_.get());
}

void Statement::require_row(int column) const {
    WS_ASSERT(has_row_, "column read without a row; check step() first");
    const bool in_range = column >= 0 && column < column_count();
    WS_ASSERT(in_range, "column index out of range");
}

ColumnType Statement::column_type(int column) const {
    require_row(column);
    switch (sqlite3_column_type(statement_.get(), column)) {
    case SQLITE_INTEGER:
        return ColumnType::Integer;
    case SQLITE_FLOAT:
        return ColumnType::Real;
    case SQLITE_TEXT:
        return ColumnType::Text;
    case SQLITE_BLOB:
        return ColumnType::Blob;
    default:
        return ColumnType::Null;
    }
}

Status Statement::expect_type(int column, ColumnType wanted) const {
    if (column_type(column) != wanted) {
        return make_error(ErrorCode::Corrupt, std::format("column {} of '{}' holds another type",
                                                          column, sqlite3_sql(statement_.get())));
    }
    return {};
}

Result<std::int64_t> Statement::column_int(int column) const {
    if (auto typed = expect_type(column, ColumnType::Integer); !typed) {
        return std::unexpected{std::move(typed.error())};
    }
    return sqlite3_column_int64(statement_.get(), column);
}

Result<double> Statement::column_real(int column) const {
    if (auto typed = expect_type(column, ColumnType::Real); !typed) {
        return std::unexpected{std::move(typed.error())};
    }
    return sqlite3_column_double(statement_.get(), column);
}

namespace {

// The bytes of a text or blob column, copied out before SQLite may reuse its buffer.
std::span<const std::byte> column_bytes(sqlite3_stmt* statement, int column) {
    const void* data = sqlite3_column_blob(statement, column);
    const int size = sqlite3_column_bytes(statement, column);
    if (data == nullptr || size <= 0) {
        return {};
    }
    WS_UNSAFE_BUFFER_BEGIN
    return {static_cast<const std::byte*>(data), static_cast<std::size_t>(size)};
    WS_UNSAFE_BUFFER_END
}

} // namespace

Result<std::string> Statement::column_text(int column) const {
    if (auto typed = expect_type(column, ColumnType::Text); !typed) {
        return std::unexpected{std::move(typed.error())};
    }
    const auto bytes = column_bytes(statement_.get(), column);
    std::string out;
    out.reserve(bytes.size());
    for (const std::byte b : bytes) {
        out.push_back(static_cast<char>(b));
    }
    return out;
}

Result<std::vector<std::byte>> Statement::column_blob(int column) const {
    if (auto typed = expect_type(column, ColumnType::Blob); !typed) {
        return std::unexpected{std::move(typed.error())};
    }
    const auto bytes = column_bytes(statement_.get(), column);
    return std::vector<std::byte>{bytes.begin(), bytes.end()};
}

Result<Transaction> Transaction::begin(Database& database, TransactionKind kind) {
    const char* const sql =
        kind == TransactionKind::Immediate ? "BEGIN IMMEDIATE" : "BEGIN DEFERRED";
    if (auto begun = database.execute(sql); !begun) {
        return std::unexpected{std::move(begun.error())};
    }
    return Transaction{database.connection_};
}

Transaction::Transaction(Transaction&& other) noexcept
    : connection_{std::move(other.connection_)}, open_{other.open_} {
    other.open_ = false;
}

Transaction::~Transaction() {
    if (!open_ || !connection_) {
        return;
    }
    const int code = sqlite3_exec(connection_->handle, "ROLLBACK", nullptr, nullptr, nullptr);
    if (code != SQLITE_OK) {
        log::error(channel(), "rollback failed: {}", sqlite3_errstr(code));
    }
}

Status Transaction::commit() {
    WS_ASSERT(open_, "commit of a transaction that is no longer open");
    const int code = sqlite3_exec(connection_->handle, "COMMIT", nullptr, nullptr, nullptr);
    if (code != SQLITE_OK) {
        // The transaction is still open; the destructor rolls it back.
        return failure(code, connection_->handle, "committing");
    }
    open_ = false;
    return {};
}

} // namespace ws::sqlite
