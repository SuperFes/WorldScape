#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::model {

// An open curve on the unit sphere through its vertices along great-circle arcs, such as the
// course of a river. Every vertex carries a width, how far to either side the curve matters there
// in metres along a reference sphere; it varies linearly along each arc. Unlike a loop the curve
// may cross itself, as it encloses nothing.
class SurfacePath {
public:
    struct Vertex {
        dmath::Vec3 direction;
        double width = 1.0;

        friend constexpr bool operator==(const Vertex&, const Vertex&) noexcept = default;
    };

    // Where on one edge, the arc from vertex `edge` to the next, the point nearest some unit
    // vector lies, and the angle to it.
    struct EdgePoint {
        double angle = 0.0;
        // From 0 at the edge's first vertex to 1 at its second.
        double along = 0.0;
    };

    // InvalidArgument unless there are at least two vertices, each a unit vector with a positive
    // finite width, and no arc is degenerate (between equal or opposite directions).
    [[nodiscard]] static Result<SurfacePath> create(std::vector<Vertex> vertices);

    [[nodiscard]] std::span<const Vertex> vertices() const noexcept { return vertices_; }
    [[nodiscard]] std::size_t edge_count() const noexcept { return vertices_.size() - 1; }
    [[nodiscard]] double max_width() const noexcept { return max_width_; }

    // A cap holding the whole curve: its centre and angular radius, pi when no smaller cap is
    // known to hold it.
    [[nodiscard]] const dmath::Vec3& cap_centre() const noexcept { return cap_centre_; }
    [[nodiscard]] double cap_angle() const noexcept { return cap_angle_; }

    [[nodiscard]] EdgePoint edge_point(std::size_t edge, const dmath::Vec3& q) const;
    // Angle from unit vector `q` to the nearest point of the curve.
    [[nodiscard]] double angle_to(const dmath::Vec3& q) const;
    // The width at a point along an edge.
    [[nodiscard]] double width_at(std::size_t edge, double along) const;
    // Edges within `angle` of unit vector `q`, in order.
    [[nodiscard]] std::vector<std::uint32_t> edges_within(const dmath::Vec3& q, double angle) const;

    friend bool operator==(const SurfacePath& a, const SurfacePath& b) noexcept {
        return a.vertices_ == b.vertices_;
    }

private:
    explicit SurfacePath(std::vector<Vertex> vertices);

    std::vector<Vertex> vertices_;
    // Unit normal of each edge's great circle.
    std::vector<dmath::Vec3> normals_;
    double max_width_ = 0.0;
    dmath::Vec3 cap_centre_;
    double cap_angle_ = 0.0;
};

} // namespace ws::model
