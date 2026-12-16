#pragma once

#include <ws/core/result.hpp>
#include <ws/geodesic/lattice.hpp>
#include <ws/mesh/solid.hpp>
#include <ws/model/evaluate.hpp>

namespace ws::surface {

// The ground inside a box, in metres from the planet's centre, as a closed solid: the lattice's
// triangles under the box raised to the ground, each of the material just below the ground at most
// of its corners, clipped to the box. Faces the box cuts take `cap`, as they show nothing: neighbouring
// boxes meet there. Boxes sharing a face build exactly the same vertices along the ground there.
//
// `field` must be made ready for every direction the box spans and the ground beneath it, and
// make a height field there. The box must not hold the centre.
[[nodiscard]] Result<mesh::Solid> ground_in_box(const model::Evaluator& field,
                                                const geodesic::Lattice& lattice,
                                                const model::Box& box, mesh::MaterialId cap);

} // namespace ws::surface
