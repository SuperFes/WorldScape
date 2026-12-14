#pragma once

#include <ws/core/result.hpp>

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <vector>

struct sqlite3_stmt;

namespace ws::sqlite {

namespace detail {
struct Connection;
struct Finalize {
    void operator()(sqlite3_stmt* statement) const noexcept;
};
} // namespace detail

enum class OpenMode : std::uint8_t {
    ReadOnly,
    ReadWrite,
    // Creates the file if it does not exist.
    Create,
};

struct OpenOptions {
    OpenMode mode = OpenMode::Create;
    // How long a statement waits for another connection's lock before failing with Busy.
    std::chrono::milliseconds busy_timeout{5000};
};

enum class ColumnType : std::uint8_t { Integer, Real, Text, Blob, Null };

class Statement;

// A connection. Statements and transactions share ownership of it, so none of them can outlive
// the handle they use. Every connection is opened serialized and with foreign keys enforced.
class Database {
public:
    [[nodiscard]] static Result<Database> open(const std::filesystem::path& file,
                                               const OpenOptions& options = {});
    // A private database that lives as long as this connection.
    [[nodiscard]] static Result<Database> open_memory();

    // Runs one or more statements that return no rows.
    [[nodiscard]] Status execute(std::string_view sql);
    // Compiles exactly one statement.
    [[nodiscard]] Result<Statement> prepare(std::string_view sql);

    [[nodiscard]] std::int64_t last_insert_rowid() const;
    // Rows changed by the most recent INSERT, UPDATE or DELETE.
    [[nodiscard]] std::int64_t changes() const;

    [[nodiscard]] Result<std::int64_t> user_version();
    [[nodiscard]] Status set_user_version(std::int64_t version);

private:
    friend class Transaction;
    explicit Database(std::shared_ptr<detail::Connection> connection) noexcept
        : connection_{std::move(connection)} {}

    std::shared_ptr<detail::Connection> connection_;
};

// A compiled statement. Parameters are 1-based, matching ?1 in SQL; columns are 0-based.
// Bound text and blobs are copied, so the caller's buffers may be released after binding.
class Statement {
public:
    [[nodiscard]] Status bind_int(int index, std::int64_t value);
    [[nodiscard]] Status bind_real(int index, double value);
    [[nodiscard]] Status bind_text(int index, std::string_view value);
    [[nodiscard]] Status bind_blob(int index, std::span<const std::byte> value);
    [[nodiscard]] Status bind_null(int index);

    // True when a row is ready to read, false when the statement has finished.
    [[nodiscard]] Result<bool> step();
    // Steps a statement that must finish without returning rows.
    [[nodiscard]] Status run();
    // Makes the statement ready to run again and clears its bindings.
    void reset() noexcept;

    // Reading a column is valid only while step() has a row ready. Values come from storage, so a
    // column holding another type is a Corrupt error rather than a silent conversion.
    [[nodiscard]] int column_count() const;
    [[nodiscard]] ColumnType column_type(int column) const;
    [[nodiscard]] Result<std::int64_t> column_int(int column) const;
    [[nodiscard]] Result<double> column_real(int column) const;
    [[nodiscard]] Result<std::string> column_text(int column) const;
    [[nodiscard]] Result<std::vector<std::byte>> column_blob(int column) const;

private:
    friend class Database;
    Statement(std::shared_ptr<detail::Connection> connection,
              std::unique_ptr<sqlite3_stmt, detail::Finalize> statement) noexcept
        : connection_{std::move(connection)}, statement_{std::move(statement)} {}

    void require_row(int column) const;
    [[nodiscard]] Status bind_result(int code, int index) const;
    [[nodiscard]] Status expect_type(int column, ColumnType wanted) const;

    // Declared first so the connection is released after the statement is finalized.
    std::shared_ptr<detail::Connection> connection_;
    std::unique_ptr<sqlite3_stmt, detail::Finalize> statement_;
    bool has_row_ = false;
};

enum class TransactionKind : std::uint8_t {
    // Takes the write lock up front, so a writer never fails halfway through on an upgrade.
    Immediate,
    // Takes locks as statements need them; for read-only work.
    Deferred,
};

// Rolls back on destruction unless commit() succeeded.
class Transaction {
public:
    [[nodiscard]] static Result<Transaction>
    begin(Database& database, TransactionKind kind = TransactionKind::Immediate);

    Transaction(const Transaction&) = delete;
    Transaction& operator=(const Transaction&) = delete;
    Transaction(Transaction&& other) noexcept;
    Transaction& operator=(Transaction&&) = delete;
    ~Transaction();

    [[nodiscard]] Status commit();

private:
    explicit Transaction(std::shared_ptr<detail::Connection> connection) noexcept
        : connection_{std::move(connection)} {}

    std::shared_ptr<detail::Connection> connection_;
    bool open_ = true;
};

} // namespace ws::sqlite
