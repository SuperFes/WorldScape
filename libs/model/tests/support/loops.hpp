#pragma once

#include <ws/dmath/math.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/model/operation.hpp>
#include <ws/model/surface_loop.hpp>
#include <ws/model/surface_path.hpp>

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

// A valley through the directions `points`, normalized, `width` metres wide either side with a
// floor `floor` metres wide either side and walls climbing `rise`, its bed falling evenly from
// `bed_from` to `bed_to` metres from the centre.
struct ValleyShape {
    double width = 30.0;
    double floor = 5.0;
    double rise = 15.0;
    double bed_from = 990.0;
    double bed_to = 985.0;
    double reference_radius = 1000.0;
    double top_radius = 1050.0;
};

inline Valley valley(const std::vector<dmath::Vec3>& points, const ValleyShape& shape) {
    std::vector<SurfacePath::Vertex> v;
    std::vector<ValleySection> sections;
    v.reserve(points.size());
    sections.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        const double t = points.size() > 1
                             ? static_cast<double>(i) / static_cast<double>(points.size() - 1)
                             : 0.0;
        v.push_back({.direction = dmath::normalized(points[i]), .width = shape.width});
        sections.push_back({.bed_radius = shape.bed_from + (t * (shape.bed_to - shape.bed_from)),
                            .floor = shape.floor,
                            .rise = shape.rise});
    }
    return Valley{
        .course = std::make_shared<const SurfacePath>(SurfacePath::create(std::move(v)).value()),
        .sections = std::make_shared<const std::vector<ValleySection>>(std::move(sections)),
        .reference_radius = shape.reference_radius,
        .top_radius = shape.top_radius};
}

// A hollow through the directions `points`, normalized, `width` metres wide either side with a
// floor `floor` metres wide either side, sinking the ground `depth` metres.
struct HollowShape {
    double width = 20.0;
    double floor = 4.0;
    double depth = 3.0;
    double reference_radius = 1000.0;
    double band = 100.0;
};

inline Hollow hollow(const std::vector<dmath::Vec3>& points, const HollowShape& shape) {
    std::vector<SurfacePath::Vertex> v;
    std::vector<HollowSection> sections;
    v.reserve(points.size());
    sections.reserve(points.size());
    for (const dmath::Vec3& p : points) {
        v.push_back({.direction = dmath::normalized(p), .width = shape.width});
        sections.push_back({.depth = shape.depth, .floor = shape.floor});
    }
    return Hollow{
        .course = std::make_shared<const SurfacePath>(SurfacePath::create(std::move(v)).value()),
        .sections = std::make_shared<const std::vector<HollowSection>>(std::move(sections)),
        .reference_radius = shape.reference_radius,
        .band = shape.band};
}

} // namespace ws::model::test
