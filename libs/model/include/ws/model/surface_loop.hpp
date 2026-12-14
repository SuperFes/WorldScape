#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::model {

// A closed curve on the unit sphere through its vertices along great-circle arcs, enclosing the
// region on its left: counter-clockwise seen from outside the sphere. Every vertex carries a
// width, which varies linearly along each arc. The curve never crosses or touches itself, so
// every point is inside or outside it by which side of its nearest arc it lies on.
class SurfaceLoop {
public:
    struct Vertex {
        dmath::Vec3 direction;
        double width = 1.0;

        friend constexpr bool operator==(const Vertex&, const Vertex&) noexcept = default;
    };

    // The loop near a point: the angle to its nearest point, negative inside, and the width there.
    struct Nearest {
        double signed_angle = 0.0;
        double width = 0.0;
    };

    // InvalidArgument unless there are at least three vertices, each a unit vector with a
    // positive finite width, no arc is degenerate (between equal or opposite directions), and no
    // two arcs cross, touch, or turn straight back on each other.
    [[nodiscard]] static Result<SurfaceLoop> create(std::vector<Vertex> vertices);

    [[nodiscard]] std::span<const Vertex> vertices() const noexcept { return vertices_; }
    [[nodiscard]] std::size_t edge_count() const noexcept { return vertices_.size(); }
    [[nodiscard]] double max_width() const noexcept { return max_width_; }

    // Solid angle of the enclosed region, in (0, 4 pi).
    [[nodiscard]] double enclosed_area() const noexcept { return area_; }

    // A cap holding the whole loop and, when it is under a hemisphere, the enclosed region: its
    // centre and angular radius. The radius is pi when no smaller cap is known to hold both.
    [[nodiscard]] const dmath::Vec3& cap_centre() const noexcept { return cap_centre_; }
    [[nodiscard]] double cap_angle() const noexcept { return cap_angle_; }

    // Nearest point to unit vector `q`, among every edge or only those listed. Listing only some
    // gives the same answer whenever the nearest edge is listed.
    [[nodiscard]] Nearest nearest(const dmath::Vec3& q) const;
    [[nodiscard]] Nearest nearest(const dmath::Vec3& q, std::span<const std::uint32_t> edges) const;

    // Angle from unit vector `q` to edge `e`, the arc from vertex e to vertex e + 1.
    [[nodiscard]] double edge_angle(std::size_t e, const dmath::Vec3& q) const;

    // Edges within `angle` of unit vector `q`, in order.
    [[nodiscard]] std::vector<std::uint32_t> edges_within(const dmath::Vec3& q, double angle) const;

    friend bool operator==(const SurfaceLoop& a, const SurfaceLoop& b) noexcept {
        return a.vertices_ == b.vertices_;
    }

private:
    explicit SurfaceLoop(std::vector<Vertex> vertices);

    struct EdgePoint {
        double angle = 0.0;
        // Where along the edge the nearest point lies, from 0 at its start to 1 at its end.
        double along = 0.0;
    };
    [[nodiscard]] EdgePoint edge_point(std::size_t e, const dmath::Vec3& q) const;
    [[nodiscard]] Nearest classify(const dmath::Vec3& q, std::size_t edge,
                                   const EdgePoint& at) const;

    std::vector<Vertex> vertices_;
    // Normal of each edge's great circle, pointing to the loop's left.
    std::vector<dmath::Vec3> normals_;
    double max_width_ = 0.0;
    double area_ = 0.0;
    dmath::Vec3 cap_centre_;
    double cap_angle_ = 0.0;
};

// Angle between two unit vectors, accurate at every angle.
[[nodiscard]] double angle_between(const dmath::Vec3& a, const dmath::Vec3& b) noexcept;

} // namespace ws::model
