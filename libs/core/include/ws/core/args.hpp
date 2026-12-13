#pragma once

#include <string>
#include <vector>

namespace ws {

// Copies main's argv into owned strings, so nothing else indexes the raw array.
[[nodiscard]] std::vector<std::string> collect_args(int argc, const char* const* argv);

} // namespace ws
