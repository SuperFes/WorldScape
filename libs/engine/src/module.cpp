#include <ws/engine/module.hpp>

#include <ws/engine/module_host.hpp>

#include <algorithm>
#include <format>

namespace ws::engine {

Status ModuleCatalog::add(ModuleInfo info) {
    if (info.name.empty() || info.name.contains('.')) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("module name '{}' must be non-empty without dots", info.name));
    }
    if (!info.create) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("module '{}' has no factory", info.name));
    }
    if (find(info.name) != nullptr) {
        return make_error(ErrorCode::AlreadyExists,
                          std::format("module '{}' is registered twice", info.name));
    }
    modules_.push_back(std::move(info));
    return {};
}

const ModuleInfo* ModuleCatalog::find(std::string_view name) const {
    const auto found =
        std::ranges::find_if(modules_, [&](const ModuleInfo& m) { return m.name == name; });
    return found == modules_.end() ? nullptr : &*found;
}

std::vector<std::string> ModuleCatalog::names() const {
    std::vector<std::string> out;
    out.reserve(modules_.size());
    for (const auto& info : modules_) {
        out.push_back(info.name);
    }
    std::ranges::sort(out);
    return out;
}

ModuleContext::ModuleContext(ModuleHost& host, const ModuleInfo& info, Config config,
                             log::ChannelId channel, report::Reporter& reporter, ModulePaths paths)
    : host_(host), info_(info), config_(std::move(config)), channel_(channel), reporter_(reporter),
      paths_(std::move(paths)) {}

bool ModuleContext::has(std::string_view name) const {
    return lookup(name).has_value();
}

Result<std::reference_wrapper<Module>> ModuleContext::lookup(std::string_view name) const {
    const bool declared = std::ranges::contains(info_.requires_modules, name) ||
                          std::ranges::contains(info_.optional_modules, name);
    if (!declared) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("module '{}' asked for '{}' without declaring it", info_.name, name));
    }
    Module* found = host_.find(name);
    if (found == nullptr) {
        return make_error(ErrorCode::NotFound, std::format("module '{}' is not running", name));
    }
    return std::ref(*found);
}

} // namespace ws::engine
