#pragma once

#include <ws/core/config.hpp>
#include <ws/core/log.hpp>
#include <ws/core/result.hpp>

#include <filesystem>
#include <memory>
#include <vector>

namespace ws::log {

// Applies a [log] table to a logger:
//
//   level = "info"                 # every channel
//   console = true
//   file = true                    # <directory>/<stem>.log, earlier runs rotated
//   directory = "log"              # relative to base_directory
//   stem = "worldscape"
//   keep = 5
//   [log.channels]
//   world = "debug"
//
// Unknown keys and level names are errors so a misspelt setting is never silently ignored. On
// success returns the sinks it attached so the caller can detach them at shutdown; on failure
// attaches nothing.
Result<std::vector<std::shared_ptr<Sink>>>
apply_config(Logger& logger, const Config& log_section,
             const std::filesystem::path& base_directory);

} // namespace ws::log
