#include <ws/spatial/cell_key.hpp>

#include <format>

namespace ws::spatial {

std::string CellKey::to_string() const {
    const CellCoord c = coord();
    return std::format("d{}({},{},{})", c.depth, c.x, c.y, c.z);
}

} // namespace ws::spatial
