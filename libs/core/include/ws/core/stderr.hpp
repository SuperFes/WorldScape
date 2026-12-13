#pragma once

#include <string_view>

namespace ws {

// Writes raw text to stderr without formatting or allocation, for paths where anything fancier
// might fail again (uncaught exceptions, startup before logging exists).
void write_stderr(std::string_view text) noexcept;

} // namespace ws
