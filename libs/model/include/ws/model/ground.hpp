#pragma once

#include <ws/model/operation.hpp>
#include <ws/model/shape.hpp>

#include <optional>
#include <span>
#include <vector>

namespace ws::model {

// Where the ground lies above each unit direction, reading the model as it is sampled at
// `spacing`: the outermost radius within `radii` where it turns from open space to solid, found
// by stepping down one spacing at a time and then narrowing to rounding. Nothing where the top
// of the range is already solid or nothing in it is. Directions are answered together, sharing
// the work of finding which operations matter where, so asking for many at once is far cheaper
// than one at a time; each answer is exactly what asking for that direction alone gives.
[[nodiscard]] std::vector<std::optional<double>> ground_radii(std::span<const Operation> ops,
                                                              std::span<const Vec3> directions,
                                                              Interval radii, double spacing);

} // namespace ws::model
