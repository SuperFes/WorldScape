#include <ws/model/surface_path.hpp>

#include "arcs.hpp"

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>
#include <ws/model/surface_loop.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <numbers>

namespace ws::model {

using dmath::Vec3;

namespace {

constexpr double unit_tolerance = 1e-9;
// Arcs shorter than this, or this close to half a turn, have no well-defined great circle.
constexpr double degenerate_angle = 1e-12;

} // namespace

Result<SurfacePath> SurfacePath::create(std::vector<Vertex> vertices) {
    if (vertices.size() < 2) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("a surface path needs two vertices, not {}", vertices.size()));
    }
    if (vertices.size() > UINT32_MAX) {
        return make_error(ErrorCode::InvalidArgument, "a surface path has too many vertices");
    }
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Vertex& v = vertices[i];
        const Vec3& d = v.direction;
        const bool finite = std::isfinite(d.x) && std::isfinite(d.y) && std::isfinite(d.z);
        if (!finite || std::abs(dmath::length(d) - 1.0) > unit_tolerance) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("surface path vertex {} is not a unit vector", i));
        }
        if (!std::isfinite(v.width) || v.width <= 0.0) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("surface path vertex {} has width {}", i, v.width));
        }
        if (i + 1 < vertices.size()) {
            const double arc = angle_between(d, vertices[i + 1].direction);
            if (arc < degenerate_angle || arc > std::numbers::pi - degenerate_angle) {
                return make_error(ErrorCode::InvalidArgument,
                                  std::format("surface path arc {} is degenerate", i));
            }
        }
    }
    return SurfacePath(std::move(vertices));
}

SurfacePath::SurfacePath(std::vector<Vertex> vertices) : vertices_(std::move(vertices)) {
    std::vector<Vec3> directions;
    directions.reserve(vertices_.size());
    for (std::size_t i = 0; i < vertices_.size(); ++i) {
        directions.push_back(vertices_[i].direction);
        max_width_ = std::max(max_width_, vertices_[i].width);
        if (i + 1 < vertices_.size()) {
            normals_.push_back(dmath::normalized(
                dmath::cross(vertices_[i].direction, vertices_[i + 1].direction)));
        }
    }
    const detail::Cap cap = detail::vertex_cap(directions);
    cap_centre_ = cap.centre;
    cap_angle_ = cap.angle < 0.5 * std::numbers::pi ? cap.angle : std::numbers::pi;
}

SurfacePath::EdgePoint SurfacePath::edge_point(std::size_t edge, const Vec3& q) const {
    WS_ASSERT(edge < edge_count(), "edge outside the path");
    const detail::ArcPoint p = detail::arc_point(vertices_[edge].direction,
                                                 vertices_[edge + 1].direction, normals_[edge], q);
    return {.angle = p.angle, .along = p.along};
}

double SurfacePath::angle_to(const Vec3& q) const {
    double best = std::numbers::pi;
    for (std::size_t e = 0; e < edge_count(); ++e) {
        best = std::min(best, edge_point(e, q).angle);
    }
    return best;
}

double SurfacePath::width_at(std::size_t edge, double along) const {
    WS_ASSERT(edge < edge_count(), "edge outside the path");
    const double from = vertices_[edge].width;
    return from + (along * (vertices_[edge + 1].width - from));
}

std::vector<std::uint32_t> SurfacePath::edges_within(const Vec3& q, double angle) const {
    std::vector<std::uint32_t> edges;
    for (std::size_t e = 0; e < edge_count(); ++e) {
        if (edge_point(e, q).angle <= angle) {
            edges.push_back(static_cast<std::uint32_t>(e));
        }
    }
    return edges;
}

} // namespace ws::model
