#pragma once

#include <ws/geodesic/grid.hpp>

#include <limits>
#include <span>
#include <vector>

namespace ws::hydrology {

// Water over a planet's surface, in canonical units: an Earth-sized planet's, so rivers follow
// the same rules on a planet of any size.

inline constexpr geodesic::CellId no_cell = std::numeric_limits<geodesic::CellId>::max();

// Millimetres a year of rain and snow that run off rather than evaporate where the mean
// temperature is `mean_c`: Budyko's balance between how much falls and how much warmth could
// evaporate.
[[nodiscard]] double runoff_mm(double precipitation_mm, double mean_c) noexcept;

// How water drains across the cells of a grid.
struct Drainage {
    // The surface water flows over, in km above the sea: the ground with every hollow filled to
    // where it spills, rising a little toward the spill so that it still drains.
    std::vector<double> surface_km;
    // The next cell downstream, lower on the surface; no_cell for cells under the sea.
    std::vector<geodesic::CellId> receiver;
    // Cubic metres a second flowing out of each cell: the runoff of every cell upstream and its
    // own.
    std::vector<double> discharge;
};

// Drains the grid's cells, each with its ground in km above the sea and its runoff, to the sea:
// every cell under the sea is an outlet, and every other reaches one.
[[nodiscard]] Drainage drain(const geodesic::Grid& grid, std::span<const double> height_km,
                             std::span<const double> runoff_mm);

// A river's cells, from its source to the cell where it ends: in the sea, or where it joins a
// larger river, whose cell it shares.
struct River {
    std::vector<geodesic::CellId> cells;
};

// Every river carrying at least `min_discharge` cubic metres a second. Each follows its larger
// branch upstream to the farthest source, and each smaller branch is a river of its own, ending
// where it joins. Largest first.
[[nodiscard]] std::vector<River> rivers(const geodesic::Grid& grid, const Drainage& drainage,
                                        double min_discharge);

} // namespace ws::hydrology
