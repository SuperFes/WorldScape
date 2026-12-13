#pragma once

#include <ws/core/log.hpp>
#include <ws/core/result.hpp>
#include <ws/engine/module.hpp>

#include <filesystem>
#include <span>
#include <string>

namespace ws::host {

struct Options {
    std::filesystem::path config = "config/worldscape.toml";
    // Write a report when the run ends, not only when it fails.
    bool report = false;
    bool list_modules = false;
    bool help = false;
};

// args excludes the program name.
[[nodiscard]] Result<Options> parse_args(std::span<const std::string> args);
[[nodiscard]] std::string usage();

// Every module compiled into this build.
Status register_builtin_modules(engine::ModuleCatalog& catalog);

// Runs the engine with the given modules and returns the process exit code. Logs go to `logger`,
// which must be the default logger so module code using ws::log reaches the same sinks.
//
// Config layout:
//   [paths]
//   var = "var"          # logs, crash dumps, reports; relative to the config file's directory
//   [log]                # see ws::log::apply_config
//   [engine]
//   modules = [...]      # see ws::engine::ModuleHost
int run(const Options& options, log::Logger& logger, const engine::ModuleCatalog& catalog);

} // namespace ws::host
