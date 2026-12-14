#pragma once

#include <ws/core/result.hpp>

#include <cstdint>

namespace ws::climate {

// Climate is worked out on the unit sphere in Earth-like units: degrees Celsius, millimetres of
// rain a year, and heights and distances in kilometres as they would be on an Earth-sized planet.
// Nothing depends on a planet's radius or relief, so the same settings give the same climates over
// the same landforms on a planet of any size. The planet turns about +z.
struct Settings {
    // Resolution as a target cell count; the grid picks the closest it can make.
    std::uint64_t cells = 40'962;
    double axial_tilt_deg = 23.44;
    // Faster rotation splits the atmosphere into more circulation cells, each with its own wind
    // belt and rain or dry band.
    double rotation_period_h = 24.0;
    // Turning the other way reverses the east-west winds.
    bool retrograde = false;
    // Added to every temperature: a warmer or colder world.
    double temperature_offset_c = 0.0;
    friend bool operator==(const Settings&, const Settings&) = default;
};

// InvalidArgument naming the first setting out of range.
[[nodiscard]] Status validate(const Settings& settings);

// Raised whenever a change to the climate model makes the same settings and landforms give a
// different climate.
inline constexpr std::uint32_t model_version = 1;

// Circulation cells in each hemisphere: three at Earth's rotation, fewer for slower turning.
[[nodiscard]] int circulation_cells(const Settings& settings);

} // namespace ws::climate
