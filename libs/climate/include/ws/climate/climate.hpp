#pragma once

#include <ws/climate/biome.hpp>
#include <ws/climate/settings.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/geodesic/grid.hpp>

#include <span>
#include <vector>

namespace ws::climate {

// Distances along the unit sphere are measured as on a planet this size.
inline constexpr double canonical_radius_km = 6371.0;

// Daily mean sunlight reaching the top of the atmosphere, in W/m^2, at a latitude given by its
// sine, on a day the sun stands over `declination` radians of latitude.
[[nodiscard]] double insolation(double sin_latitude, double declination) noexcept;

// The direction the surface wind blows at a unit direction, along the surface: trade winds,
// westerlies and polar easterlies, as many belts as the rotation makes, each turning toward the
// rising air at its edge.
[[nodiscard]] dmath::Vec3 wind(const Settings& settings, const dmath::Vec3& direction) noexcept;

// The climate of every cell of the grid over landforms given as each cell's ground height in
// kilometres above sea level, negative under the sea: sunlight by latitude and season, cooling
// with height, seasons damped by the sea upwind, rain from moisture the wind carries in off the
// sea, wrung out where the ground rises and scarce in the lee of mountains.
[[nodiscard]] std::vector<Climate>
simulate(const geodesic::Grid& grid, std::span<const double> height_km, const Settings& settings);

} // namespace ws::climate
