#include <ws/core/args.hpp>

#include <ws/core/unsafe.hpp>

#include <cstddef>
#include <span>

namespace ws {

std::vector<std::string> collect_args(int argc, const char* const* argv) {
    std::vector<std::string> out;
    if (argc <= 0 || argv == nullptr) {
        return out;
    }
    WS_UNSAFE_BUFFER_BEGIN
    const std::span<const char* const> raw(argv, static_cast<std::size_t>(argc));
    WS_UNSAFE_BUFFER_END
    out.reserve(raw.size());
    for (const char* arg : raw) {
        out.emplace_back(arg != nullptr ? arg : "");
    }
    return out;
}

} // namespace ws
