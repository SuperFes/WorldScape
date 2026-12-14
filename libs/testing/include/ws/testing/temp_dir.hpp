#pragma once

#include <filesystem>
#include <format>
#include <random>
#include <string_view>
#include <system_error>

namespace ws::testing {

// A fresh directory under the system temp dir, removed with everything in it when this goes out
// of scope. The random suffix keeps tests that ctest runs in parallel out of each other's way.
class TempDir {
public:
    explicit TempDir(std::string_view name)
        : path_{std::filesystem::temp_directory_path() /
                std::format("ws_{}_{:016x}", name, std::random_device{}())} {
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

    [[nodiscard]] const std::filesystem::path& path() const noexcept { return path_; }

private:
    std::filesystem::path path_;
};

} // namespace ws::testing
