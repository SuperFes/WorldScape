#pragma once

#include <ws/core/result.hpp>
#include <ws/geodesic/lattice.hpp>
#include <ws/mesh/sheet.hpp>
#include <ws/model/evaluate.hpp>

namespace ws::surface {

// The ground's surface within a box, facing the air: open where it leaves the box, as the
// planet's surface goes on into the next. What lies beneath it is never stored; the box's corners
// inside the ground are enough to make the box's share of the solid again when an edit needs it.
struct Patch {
    mesh::TriangleMesh ground;
    mesh::CornerMask solid_corners = 0;

    friend bool operator==(const Patch&, const Patch&) = default;
};

[[nodiscard]] mesh::BoxBounds bounds_of(const model::Box& box) noexcept;

// The ground inside a box, in metres from the planet's centre: the lattice's triangles under the
// box raised to the ground, each of the material just below the ground at most of its corners,
// cut to the box. Boxes sharing a side make exactly the same vertices along it.
//
// `field` must be made ready for every direction the box spans and the ground beneath it, and
// make a height field there. The box must not hold the centre.
[[nodiscard]] Result<Patch> ground_in_box(const model::Evaluator& field,
                                          const geodesic::Lattice& lattice, const model::Box& box);

} // namespace ws::surface
