#pragma once

#include <ws/core/config.hpp>
#include <ws/core/log.hpp>
#include <ws/core/report.hpp>
#include <ws/core/result.hpp>
#include <ws/engine/module.hpp>

#include <memory>
#include <span>
#include <string>
#include <vector>

namespace ws::engine {

// Starts the requested modules (plus what they require) in dependency order and stops them in
// reverse. Configuration:
//
//   [engine]
//   modules = ["world", "render"]
//   [modules.world]                # handed to the world module as its config
//   seed = 42
class ModuleHost {
public:
    ModuleHost(const ModuleCatalog& catalog, log::Logger& logger, report::Reporter& reporter,
               ModulePaths paths);
    ModuleHost(const ModuleHost&) = delete;
    ModuleHost& operator=(const ModuleHost&) = delete;
    ModuleHost(ModuleHost&&) = delete;
    ModuleHost& operator=(ModuleHost&&) = delete;
    ~ModuleHost();

    // Start order for the requested modules: each module after its dependencies, otherwise in
    // request order. Unknown names and dependency cycles are errors.
    [[nodiscard]] Result<std::vector<std::string>>
    resolve(std::span<const std::string> requested) const;

    // Reads [engine].modules and [modules.*] from the root config. On failure, every module
    // already started is stopped again before the error is returned.
    Status start(const Config& root);
    void stop() noexcept;

    [[nodiscard]] std::vector<std::string> running() const;
    [[nodiscard]] Module* find(std::string_view name) const;

private:
    struct Running {
        std::string name;
        std::unique_ptr<Module> module;
    };

    void fill_report(report::Report& report) const;

    const ModuleCatalog& catalog_;
    log::Logger& logger_;
    report::Reporter& reporter_;
    ModulePaths paths_;
    log::ChannelId channel_;
    report::Reporter::ProviderId provider_;
    std::vector<Running> running_;
};

} // namespace ws::engine
