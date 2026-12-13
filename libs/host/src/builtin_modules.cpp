#include <ws/host/host.hpp>

namespace ws::host {

Status register_builtin_modules(engine::ModuleCatalog& /*catalog*/) {
    return {};
}

} // namespace ws::host
