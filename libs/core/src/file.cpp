#include <ws/core/file.hpp>

#include <format>
#include <fstream>
#include <iterator>

namespace ws {

Status write_file(const std::filesystem::path& path, std::span<const std::byte> data) {
    std::ofstream out(path, std::ios::out | std::ios::binary | std::ios::trunc);
    if (!out) {
        return make_error(ErrorCode::Io,
                          std::format("cannot open '{}' for writing", path.string()));
    }
    // NOLINTNEXTLINE(cppcoreguidelines-pro-type-reinterpret-cast): streams write chars
    out.write(reinterpret_cast<const char*>(data.data()),
              static_cast<std::streamsize>(data.size()));
    out.close();
    if (!out) {
        return make_error(ErrorCode::Io, std::format("failed writing '{}'", path.string()));
    }
    return {};
}

Result<std::vector<std::byte>> read_file(const std::filesystem::path& path) {
    std::ifstream in(path, std::ios::in | std::ios::binary);
    if (!in) {
        return make_error(ErrorCode::Io,
                          std::format("cannot open '{}' for reading", path.string()));
    }
    std::vector<std::byte> data;
    for (auto it = std::istreambuf_iterator<char>(in); it != std::istreambuf_iterator<char>();
         ++it) {
        data.push_back(static_cast<std::byte>(*it));
    }
    if (in.bad()) {
        return make_error(ErrorCode::Io, std::format("failed reading '{}'", path.string()));
    }
    return data;
}

} // namespace ws
