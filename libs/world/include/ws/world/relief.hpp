#pragma once

#include <ws/model/operation.hpp>
#include <ws/tectonics/simulation.hpp>

#include <cstddef>
#include <vector>

namespace ws::world {

// Canonical elevations (Earth-like km) become metres at this ratio to the relief: a planet's
// relief is how far its tallest mountains, about 8 km on Earth, rise.
inline constexpr double canonical_peak_km = 8.0;

// Contour interval of the sculpted relief, in canonical km.
inline constexpr double relief_interval_km = 0.5;

// The relief a tectonic simulation leaves, sculpted: every contour loop of its elevation
// becomes an uplift raising the ground inside it by one contour interval, easing over the
// distance the ground takes to climb that interval there. Loops enclosing more than half the
// sphere lower the smaller side instead, so every uplift stays local; what that leaves over at
// each level is a constant, carried by the base height. The contours fall on whole intervals
// from sea level, so the sea level is itself a contour: the coast follows the simulation's, and
// no stretch of ground is left flat at the height of the sea.
struct Relief {
    // Height above the radius of the sphere the uplifts build on.
    double base_height_m = 0.0;
    std::vector<model::Uplift> uplifts;

    std::size_t levels = 0;
    std::size_t vertices = 0;
    // Loops too small to keep their shape after simplification.
    std::size_t dropped_loops = 0;
    // Share of sampled cells and levels where the uplifts put the cell on the same side of the
    // level as the simulation does.
    double fidelity = 0.0;
    // The lowest and highest ground the uplifts make, above the radius: the simulation's
    // extremes, widened by the contour intervals the sculpting can stray from it.
    double lowest_m = 0.0;
    double highest_m = 0.0;
};

// `sea_level_m` is the sea's height above the radius.
[[nodiscard]] Relief tectonic_relief(const tectonics::Simulation& simulation, double radius_m,
                                     double relief_m, double sea_level_m);

} // namespace ws::world
