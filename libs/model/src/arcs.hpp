#pragma once

#include <ws/dmath/vec3.hpp>

#include <span>

namespace ws::model::detail {

// The point of the great-circle arc from `a` to `b`, under half a turn, nearest unit vector `q`:
// the angle to it, and where along the arc it lies, from 0 at `a` to 1 at `b`. `normal` is the
// unit normal of the arc's great circle, a cross b normalized.
struct ArcPoint {
    double angle = 0.0;
    double along = 0.0;
};

// Unit normal of the great circle through unit vectors `a` and `b`, a cross b normalized. Taken
// as a cross (b - a), which is the same but keeps its precision however near the two lie: a cross
// b loses as many digits as the angle between them is small.
[[nodiscard]] dmath::Vec3 arc_normal(const dmath::Vec3& a, const dmath::Vec3& b);

[[nodiscard]] ArcPoint arc_point(const dmath::Vec3& a, const dmath::Vec3& b,
                                 const dmath::Vec3& normal, const dmath::Vec3& q);

// A cap of the sphere holding every one of the unit vectors: its centre, their mean direction,
// and the angle to the farthest. Under a hemisphere the cap is convex, so it also holds every
// arc between them. The angle is pi when they have no mean direction.
struct Cap {
    dmath::Vec3 centre;
    double angle = 0.0;
};

[[nodiscard]] Cap vertex_cap(std::span<const dmath::Vec3> directions);

} // namespace ws::model::detail
