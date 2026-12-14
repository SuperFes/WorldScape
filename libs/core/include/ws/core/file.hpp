#pragma once

#include <ws/core/result.hpp>

#include <cstddef>
#include <filesystem>
#include <span>
#include <vector>

namespace ws {

// Replaces the file's contents with `data`.
[[nodiscard]] Status write_file(const std::filesystem::path& path, std::span<const std::byte> data);

[[nodiscard]] Result<std::vector<std::byte>> read_file(const std::filesystem::path& path);

} // namespace ws
