#pragma once

#include <ws/core/log.hpp>
#include <ws/core/result.hpp>

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <memory>

namespace ws::log {

// Writes to stderr, coloured by level when stderr is a terminal.
class ConsoleSink final : public Sink {
public:
    struct Options {
        Level min_level = Level::Trace;
        // Source location on Warn and above; the file sink always carries it.
        bool location_from_warn = true;
    };

    ConsoleSink();
    explicit ConsoleSink(Options options);
    void write(const Record& record) override;
    void flush() override;

private:
    Options options_;
    bool colour_;
};

// Appends to <directory>/<stem>.log after rotating earlier runs to <stem>.1.log ... <stem>.N.log.
class FileSink final : public Sink {
public:
    struct Options {
        std::filesystem::path directory;
        std::string stem = "worldscape";
        std::size_t keep = 5;
        Level min_level = Level::Trace;
    };

    static Result<std::shared_ptr<FileSink>> open(Options options);

    void write(const Record& record) override;
    void flush() override;
    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

    // Use open(); public only so make_shared can reach it.
    FileSink(Options options, std::filesystem::path path, std::ofstream stream);

private:
    Options options_;
    std::filesystem::path path_;
    std::ofstream stream_;
};

} // namespace ws::log
