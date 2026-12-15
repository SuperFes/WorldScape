#pragma once

#include <ws/geodesic/grid.hpp>
#include <ws/model/operation.hpp>
#include <ws/tectonics/simulation.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace ws::world {

// Canonical elevations (Earth-like km) become metres at this ratio to the relief: a planet's
// relief is how far its tallest mountains, about 8 km on Earth, rise.
inline constexpr double canonical_peak_km = 8.0;

// Contour intervals of the sculpted relief, in canonical km: the finest near the sea, the
// coarsest far above or below it.
inline constexpr double finest_relief_interval_km = 1.0 / 32.0;
inline constexpr double relief_interval_km = 0.5;
// The relief a tectonic simulation leaves, sculpted: every contour loop of its elevation,
// smoothed into a curve rather than following the zigzag between cells, becomes an uplift raising
// the ground inside it by half the intervals either side, easing from the contour below to the one
// above, so stacked contours build even slopes. Loops enclosing more than half the sphere lower the
// smaller side instead, so every uplift stays local; what that leaves over at each level is a
// constant, carried by the base height. One contour lies at sea level, so the coast follows the
// simulation's, and the rest lie closer together the nearer they are to the sea, where most land
// lies and the smallest rises show.
struct Relief {
    // Height above the radius of the sphere the uplifts build on.
    double base_height_m = 0.0;
    std::vector<model::Uplift> uplifts;

    std::size_t levels = 0;
    std::size_t vertices = 0;
    // Loops too small to keep their shape after simplification.
    std::size_t dropped_loops = 0;
    // Loops kept as traced because smoothing would have made them cross themselves.
    std::size_t unsmoothed_loops = 0;
    // Share of sampled cells and levels where the uplifts put the cell on the same side of the
    // level as the simulation does, of cells whose neighbours all lie on that side too.
    double fidelity = 0.0;
    // The lowest and highest ground the uplifts make, above the radius: the simulation's
    // extremes, widened by the contour intervals the sculpting can stray from it.
    double lowest_m = 0.0;
    double highest_m = 0.0;
    // Spacing of the simulation's cells on the planet: the finest shape its outlines can hold.
    double cell_m = 0.0;
};

// `sea_level_m` is the sea's height above the radius.
[[nodiscard]] Relief tectonic_relief(const tectonics::Simulation& simulation, double radius_m,
                                     double relief_m, double sea_level_m);
// The same for any elevation over the grid's cells, in canonical km.
[[nodiscard]] Relief sculpted_relief(const geodesic::Grid& grid, std::span<const double> elevation,
                                     double radius_m, double relief_m, double sea_level_m);

} // namespace ws::world
