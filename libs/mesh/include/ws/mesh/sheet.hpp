#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/mesh/triangle_mesh.hpp>

#include <cstdint>

// A closed surface kept box by box: each box holds only the sheet of the surface inside it, open
// where the surface leaves the box, and which of its corners lie inside the surface. The volume
// is never stored; a box's share of it is made again from those whenever an operation needs it.
namespace ws::mesh {

// An axis-aligned box: corner k has x from max when bit 0 of k is set, y when bit 1, z when bit 2.
struct BoxBounds {
    dmath::Vec3 min;
    dmath::Vec3 max;

    [[nodiscard]] dmath::Vec3 corner(unsigned k) const noexcept;
};

// One bit per corner of a box, set where the corner lies inside the surface.
using CornerMask = std::uint8_t;

// The part of a surface inside the box. Boxes sharing a side cut exactly the same vertices along
// it, as every point the cut makes is worked out from the triangle's own corners and the planes,
// never from points an earlier plane made. A face lying in a side of the box belongs to the box it
// faces out of. Vertices at the same position are joined.
[[nodiscard]] TriangleMesh clip_to_box(const TriangleMesh& surface, const BoxBounds& box);

// The box's share of the volume the sheet bounds: the sheet with the box's sides filled where they
// lie inside it, as faces of `closing`. Every open edge of the sheet must lie in one side of the
// box, and `inside` must agree with where the sheet crosses the box's edges.
[[nodiscard]] Result<TriangleMesh> close_in_box(const TriangleMesh& sheet, const BoxBounds& box,
                                                CornerMask inside, MaterialId closing);

struct BoxSheet {
    TriangleMesh sheet;
    CornerMask inside = 0;
};

// The reverse of close_in_box(): a closed mesh inside the box, whose faces of `closing` fill its
// sides, as its sheet and corners. Vertices of those faces that a boolean left a rounding error
// off the side they lie in are put back on it, so boxes either side of it still agree.
[[nodiscard]] Result<BoxSheet> open_in_box(const TriangleMesh& closed, const BoxBounds& box,
                                           MaterialId closing);

} // namespace ws::mesh
