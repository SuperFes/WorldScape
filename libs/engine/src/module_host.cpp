#include <ws/engine/module_host.hpp>

#include <algorithm>
#include <chrono>
#include <format>
#include <map>
#include <ranges>

namespace ws::engine {

namespace {

enum class Mark : std::uint8_t { Unvisited, Visiting, Done };

struct Resolver {
    const ModuleCatalog& catalog;
    std::map<std::string, Mark, std::less<>> marks;
    std::vector<std::string> order;
    std::vector<std::string> path;

    // Depth is bounded by the number of built modules.
    Status visit(std::string_view name, std::string_view wanted_by) { // NOLINT(misc-no-recursion)
        const ModuleInfo* info = catalog.find(name);
        if (info == nullptr) {
            if (wanted_by.empty()) {
                return make_error(ErrorCode::NotFound,
                                  std::format("unknown module '{}' (built: {})", name,
                                              std::format("{}", catalog.names())));
            }
            return make_error(
                ErrorCode::NotFound,
                std::format("module '{}' requires '{}', which is not built", wanted_by, name));
        }
        auto& mark = marks[std::string(name)];
        if (mark == Mark::Done) {
            return {};
        }
        if (mark == Mark::Visiting) {
            std::string cycle;
            const auto start = std::ranges::find(path, name);
            for (const auto& step : std::ranges::subrange(start, path.end())) {
                cycle += std::format("{} -> ", step);
            }
            return make_error(ErrorCode::DependencyCycle,
                              std::format("module dependency cycle: {}{}", cycle, name));
        }
        mark = Mark::Visiting;
        path.emplace_back(name);
        for (const auto& dependency : info->requires_modules) {
            if (auto status = visit(dependency, name); !status) {
                return status;
            }
        }
        path.pop_back();
        marks[std::string(name)] = Mark::Done;
        order.emplace_back(name);
        return {};
    }
};

} // namespace

ModuleHost::ModuleHost(const ModuleCatalog& catalog, log::Logger& logger,
                       report::Reporter& reporter, ModulePaths paths)
    : catalog_(catalog), logger_(logger), reporter_(reporter), paths_(std::move(paths)),
      channel_(logger.channel("engine")),
      provider_(reporter.add_provider([this](report::Report& r) { fill_report(r); })) {}

ModuleHost::~ModuleHost() {
    stop();
    reporter_.remove_provider(provider_);
}

Result<std::vector<std::string>> ModuleHost::resolve(std::span<const std::string> requested) const {
    Resolver resolver{.catalog = catalog_, .marks = {}, .order = {}, .path = {}};
    for (const auto& name : requested) {
        if (auto status = resolver.visit(name, ""); !status) {
            return std::unexpected(std::move(status.error()));
        }
    }

    // Optional dependencies only order modules that are enabled anyway; move each module after
    // any optional dependency that ended up later in the list.
    auto& order = resolver.order;
    bool moved = true;
    for (std::size_t pass = 0; moved && pass <= order.size(); ++pass) {
        moved = false;
        for (std::size_t i = 0; i < order.size() && !moved; ++i) {
            const ModuleInfo* info = catalog_.find(order.at(i));
            for (const auto& optional : info->optional_modules) {
                const auto at = std::ranges::find(order, optional);
                if (at == order.end()) {
                    continue;
                }
                const auto j = static_cast<std::size_t>(at - order.begin());
                if (j > i) {
                    std::string name = std::move(order.at(i));
                    order.erase(order.begin() + static_cast<std::ptrdiff_t>(i));
                    order.insert(order.begin() + static_cast<std::ptrdiff_t>(j), std::move(name));
                    moved = true;
                    break;
                }
            }
        }
    }
    if (moved) {
        return make_error(ErrorCode::DependencyCycle,
                          "optional module dependencies form a cycle among enabled modules");
    }
    return std::move(order);
}

Status ModuleHost::start(const Config& root) {
    if (!running_.empty()) {
        return make_error(ErrorCode::InvalidArgument, "modules are already running");
    }
    auto requested = root.get_or<std::vector<std::string>>("engine.modules", {});
    if (!requested) {
        return std::unexpected(std::move(requested.error()));
    }
    auto order = resolve(*requested);
    if (!order) {
        return std::unexpected(std::move(order.error()));
    }

    auto module_tables = root.section_or_empty("modules");
    if (!module_tables) {
        return std::unexpected(std::move(module_tables.error()));
    }
    if (auto configured = module_tables->keys()) {
        for (const auto& name : *configured) {
            if (!std::ranges::contains(*order, name)) {
                logger_.submit(log::Level::Warn, channel_, std::source_location::current(),
                               std::format("[modules.{}] is configured but the module is not "
                                           "enabled; its settings are ignored",
                                           name));
            }
        }
    }

    for (const auto& name : *order) {
        if (!std::ranges::contains(*requested, name)) {
            logger_.submit(log::Level::Info, channel_, std::source_location::current(),
                           std::format("enabling '{}' as a dependency", name));
        }
    }

    for (const auto& name : *order) {
        const ModuleInfo* info = catalog_.find(name);
        auto config = module_tables->section_or_empty(name);
        if (!config) {
            stop();
            return std::unexpected(std::move(config.error()));
        }
        ModuleContext context(*this, *info, std::move(*config), logger_.channel(name), reporter_,
                              paths_);
        std::unique_ptr<Module> module = info->create();
        if (!module) {
            stop();
            return make_error(ErrorCode::InitFailed,
                              std::format("module '{}' factory returned nothing", name));
        }

        const auto began = std::chrono::steady_clock::now();
        Status status = module->start(context);
        const auto took =
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began)
                .count();
        if (!status) {
            logger_.submit(log::Level::Error, channel_, std::source_location::current(),
                           std::format("module '{}' failed to start after {:.1f} ms: {}", name,
                                       took, status.error().describe()));
            stop();
            return make_error(ErrorCode::InitFailed, std::format("module '{}' failed to start: {}",
                                                                 name, status.error().message));
        }
        logger_.submit(log::Level::Info, channel_, std::source_location::current(),
                       std::format("started '{}' in {:.1f} ms", name, took));
        running_.push_back(Running{.name = name, .module = std::move(module)});
    }
    return {};
}

void ModuleHost::stop() noexcept {
    while (!running_.empty()) {
        Running& last = running_.back();
        last.module->stop();
        logger_.submit(log::Level::Info, channel_, std::source_location::current(),
                       std::format("stopped '{}'", last.name));
        running_.pop_back();
    }
}

std::vector<std::string> ModuleHost::running() const {
    std::vector<std::string> out;
    out.reserve(running_.size());
    for (const auto& entry : running_) {
        out.push_back(entry.name);
    }
    return out;
}

Module* ModuleHost::find(std::string_view name) const {
    const auto found =
        std::ranges::find_if(running_, [&](const Running& r) { return r.name == name; });
    return found == running_.end() ? nullptr : found->module.get();
}

void ModuleHost::fill_report(report::Report& report) const {
    auto& summary = report.section("modules");
    summary.add("built", std::format("{}", catalog_.names()));
    summary.add("running", std::format("{}", running()));
    for (const auto& entry : running_) {
        auto& section = report.section(std::format("module {}", entry.name));
        entry.module->report(section);
    }
}

} // namespace ws::engine
