#pragma once

#include <ws/dmath/math.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/model/surface_loop.hpp>

#include <memory>
#include <numbers>
#include <vector>

namespace ws::model::test {

// A regular polygon of `sides` vertices `angle` radians from `axis`, counter-clockwise seen from
// outside, every vertex `width` metres wide.
inline std::shared_ptr<const SurfaceLoop> ring(const dmath::Vec3& axis, double angle, int sides,
                                               double width) {
    const dmath::Vec3 up = dmath::normalized(axis);
    const dmath::Vec3 helper = std::abs(up.z) < 0.9 ? dmath::Vec3{.z = 1.0} : dmath::Vec3{.x = 1.0};
    const dmath::Vec3 east = dmath::normalized(dmath::cross(helper, up));
    const dmath::Vec3 north = dmath::cross(up, east);
    std::vector<SurfaceLoop::Vertex> v;
    v.reserve(static_cast<std::size_t>(sides));
    for (int i = 0; i < sides; ++i) {
        const double around = 2.0 * std::numbers::pi * i / sides;
        const dmath::Vec3 d =
            (up * dmath::cos(angle)) +
            (((east * dmath::cos(around)) + (north * dmath::sin(around))) * dmath::sin(angle));
        v.push_back({.direction = dmath::normalized(d), .width = width});
    }
    return std::make_shared<const SurfaceLoop>(SurfaceLoop::create(std::move(v)).value());
}

} // namespace ws::model::test
