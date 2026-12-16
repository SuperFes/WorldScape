#pragma once

#include <ws/core/result.hpp>
#include <ws/mesh/solid.hpp>
#include <ws/model/operation.hpp>

#include <functional>

namespace ws::surface {

// The shape as a solid of `material`, its facets' edges no longer than about `edge` metres: the
// same mesh wherever it is made from the same shape and edge, as patches either side of a seam
// each make it for themselves.
[[nodiscard]] Result<mesh::Solid> shape_solid(const model::Shape& shape, double edge,
                                              mesh::MaterialId material);

// What the solid is made of at a point inside it.
using MaterialInside = std::function<mesh::MaterialId(const dmath::Vec3&)>;

// The patch of the ground inside `box` with a shape added, carved out or kept: an addition fills
// only the box's share of the shape, so patches never reach past their boxes. Faces the shape
// leaves cut into the ground take what the ground is made of just behind them. Shapes are made
// as shape_solid() makes them; blended seams cannot be made of facets and are refused.
[[nodiscard]] Result<mesh::Solid> apply_shape(const mesh::Solid& patch, const model::ShapeOp& op,
                                              const model::Box& box, double edge,
                                              mesh::MaterialId cap,
                                              const MaterialInside& material_inside);

} // namespace ws::surface
