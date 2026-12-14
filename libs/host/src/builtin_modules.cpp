#include <ws/host/host.hpp>
#include <ws/world_module/world_module.hpp>

namespace ws::host {

Status register_builtin_modules(engine::ModuleCatalog& catalog) {
    return catalog.add(world_module::world_module_info());
}

} // namespace ws::host
