#include <ws/core/parallel.hpp>

#include <algorithm>

namespace ws {

unsigned resolve_threads(unsigned requested) noexcept {
    if (requested != 0) {
        return requested;
    }
    return std::max(1U, std::thread::hardware_concurrency());
}

} // namespace ws
