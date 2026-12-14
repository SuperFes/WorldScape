#pragma once

#include <ws/core/config.hpp>
#include <ws/core/log.hpp>
#include <ws/core/report.hpp>
#include <ws/core/result.hpp>

#include <filesystem>
#include <format>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace ws::engine {

class ModuleHost;
class ModuleContext;

// A unit of the engine that can be switched on at startup. The set of modules is open (games and
// tools add their own) and calls happen at start and stop only, so this is a virtual interface.
class Module {
public:
    Module() = default;
    Module(const Module&) = delete;
    Module& operator=(const Module&) = delete;
    Module(Module&&) = delete;
    Module& operator=(Module&&) = delete;
    virtual ~Module() = default;

    // Dependencies are already started. A failure stops every module started before this one.
    virtual Status start(ModuleContext& context) = 0;
    // Called in reverse start order; dependencies are still running.
    virtual void stop() noexcept {}
    virtual void report(report::Section& /*section*/) const {}
};

// Where a run keeps its files: the directory of the config file, against which configured paths
// are resolved, and the directory for runtime output (logs, reports, worlds).
struct ModulePaths {
    std::filesystem::path config_dir;
    std::filesystem::path var;
};

struct ModuleInfo {
    std::string name;
    std::string description;
    // Started first, and enabled automatically when this module is.
    std::vector<std::string> requires_modules;
    // Started first only if enabled some other way.
    std::vector<std::string> optional_modules;
    std::function<std::unique_ptr<Module>()> create;
};

// Every module compiled into this build. Filled explicitly at startup, never by static
// initialisers, which static linking would silently drop.
class ModuleCatalog {
public:
    Status add(ModuleInfo info);
    [[nodiscard]] const ModuleInfo* find(std::string_view name) const;
    [[nodiscard]] std::vector<std::string> names() const;

private:
    std::vector<ModuleInfo> modules_;
};

// What a module sees while starting: its own config table and log channel, the reporter, and
// the modules it declared as dependencies.
class ModuleContext {
public:
    ModuleContext(ModuleHost& host, const ModuleInfo& info, Config config, log::ChannelId channel,
                  report::Reporter& reporter, ModulePaths paths);

    [[nodiscard]] const Config& config() const noexcept { return config_; }
    [[nodiscard]] log::ChannelId channel() const noexcept { return channel_; }
    [[nodiscard]] report::Reporter& reporter() const noexcept { return reporter_; }
    [[nodiscard]] const ModulePaths& paths() const noexcept { return paths_; }

    // A running dependency by name and type. Asking for a module not declared as required or
    // optional is an error, so dependencies are always visible in ModuleInfo.
    template <typename T>
    [[nodiscard]] Result<std::reference_wrapper<T>> dependency(std::string_view name) const;

    // Whether an optional dependency is running.
    [[nodiscard]] bool has(std::string_view name) const;

private:
    [[nodiscard]] Result<std::reference_wrapper<Module>> lookup(std::string_view name) const;

    ModuleHost& host_;
    const ModuleInfo& info_;
    Config config_;
    log::ChannelId channel_;
    report::Reporter& reporter_;
    ModulePaths paths_;
};

template <typename T>
Result<std::reference_wrapper<T>> ModuleContext::dependency(std::string_view name) const {
    auto found = lookup(name);
    if (!found) {
        return std::unexpected(std::move(found.error()));
    }
    auto* typed = dynamic_cast<T*>(&found->get());
    if (typed == nullptr) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("module '{}' is not of the requested type", name));
    }
    return std::ref(*typed);
}

} // namespace ws::engine
