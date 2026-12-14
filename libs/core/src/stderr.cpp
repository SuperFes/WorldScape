#include <ws/core/stderr.hpp>

#include <ws/core/unsafe.hpp>

#include <cstdio>

namespace ws {

void write_stderr(std::string_view text) noexcept {
    WS_UNSAFE_BUFFER_BEGIN
    static_cast<void>(std::fwrite(text.data(), 1, text.size(), stderr));
    WS_UNSAFE_BUFFER_END
    static_cast<void>(std::fflush(stderr));
}

} // namespace ws
