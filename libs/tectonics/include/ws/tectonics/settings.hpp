#pragma once

#include <ws/core/result.hpp>

#include <cstdint>

namespace ws::tectonics {

// The simulation runs on the unit sphere in Earth-like units: kilometres of crust and elevation,
// millions of years, degrees of arc per million years. Nothing depends on a planet's radius; the
// terrain stage scales the resulting relief to the planet.
struct Settings {
    std::uint64_t seed = 0;
    // Resolution as a target cell count; the grid picks the closest it can make.
    std::uint64_t cells = 40'962;
    int plates = 12;
    // Share of the surface that starts as continental crust.
    double continental_fraction = 0.3;
    double duration_myr = 300.0;
    // Angular speed of the fastest plate. Earth's fastest move about 0.9 degrees per Myr.
    double max_speed_deg_per_myr = 0.9;
    // Mean time between rifts splitting the largest plate; plates locked in continental
    // collision weld together on their own, so this sets how often supercontinents break up.
    double rift_interval_myr = 60.0;
};

// InvalidArgument naming the first setting out of range.
[[nodiscard]] Status validate(const Settings& settings);

} // namespace ws::tectonics
