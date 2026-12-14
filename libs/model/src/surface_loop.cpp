#include <ws/model/surface_loop.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

namespace ws::model {

using dmath::Vec3;

namespace {

constexpr double unit_tolerance = 1e-9;
// Arcs shorter than this, or this close to half a turn, have no well-defined great circle.
constexpr double degenerate_angle = 1e-12;

// Turn from the arc arriving at `v` to the arc leaving it, positive to the left.
double turn(const Vec3& u, const Vec3& v, const Vec3& w) noexcept {
    const Vec3 in = dmath::cross(dmath::cross(u, v), v);
    const Vec3 out = dmath::cross(dmath::cross(v, w), v);
    return dmath::atan2(dmath::dot(dmath::cross(in, out), v), dmath::dot(in, out));
}

// Whether arcs a-b and c-d, each under half a turn, share a point. Touching counts.
bool arcs_meet(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d) noexcept {
    const Vec3 n1 = dmath::cross(a, b);
    const Vec3 n2 = dmath::cross(c, d);
    const double sc = dmath::dot(n1, c);
    const double sd = dmath::dot(n1, d);
    const double sa = dmath::dot(n2, a);
    const double sb = dmath::dot(n2, b);
    if ((sc > 0.0 && sd > 0.0) || (sc < 0.0 && sd < 0.0) || (sa > 0.0 && sb > 0.0) ||
        (sa < 0.0 && sb < 0.0)) {
        return false;
    }
    // The great circles meet at t and -t; one of them must lie on both arcs.
    const Vec3 t = dmath::cross(n1, n2);
    const auto on = [](const Vec3& p, const Vec3& from, const Vec3& to, const Vec3& n) {
        return dmath::dot(dmath::cross(from, p), n) >= 0.0 &&
               dmath::dot(dmath::cross(p, to), n) >= 0.0;
    };
    const std::array<Vec3, 2> meetings{t, t * -1.0};
    return std::ranges::any_of(meetings,
                               [&](const Vec3& p) { return on(p, a, b, n1) && on(p, c, d, n2); });
}

// The first pair of arcs of the loop that cross or touch, other than neighbours meeting at the
// vertex they share, or that turn straight back on each other. Arcs are swept in order of their
// lowest x so that only those overlapping along x are compared.
std::optional<std::pair<std::size_t, std::size_t>>
first_crossing(std::span<const SurfaceLoop::Vertex> v) {
    const std::size_t n = v.size();
    struct Span {
        double lo = 0.0;
        double hi = 0.0;
        std::size_t edge = 0;
    };
    std::vector<Span> spans(n);
    for (std::size_t e = 0; e < n; ++e) {
        const Vec3& a = v[e].direction;
        const Vec3& b = v[(e + 1) % n].direction;
        const Vec3& u = v[(e + n - 1) % n].direction;
        if (std::abs(turn(u, a, b)) > std::numbers::pi - 1e-9) {
            return std::pair{(e + n - 1) % n, e};
        }
        // An arc under half a turn lies within the sphere's cap around its midpoint holding both
        // ends, so within that cap's chord of the midpoint.
        const Vec3 mid = dmath::normalized(a + b);
        const double chord = std::max(dmath::length(a - mid), dmath::length(b - mid)) + 1e-12;
        spans[e] = {.lo = mid.x - chord, .hi = mid.x + chord, .edge = e};
    }
    std::ranges::sort(spans, {}, [](const Span& s) { return std::pair{s.lo, s.edge}; });
    std::vector<std::size_t> open;
    for (std::size_t k = 0; k < spans.size(); ++k) {
        const Span& s = spans[k];
        std::erase_if(open, [&](std::size_t i) { return spans[i].hi < s.lo; });
        const std::size_t e = s.edge;
        for (const std::size_t i : open) {
            const std::size_t f = spans[i].edge;
            if ((e + 1) % n == f || (f + 1) % n == e) {
                continue;
            }
            if (arcs_meet(v[e].direction, v[(e + 1) % n].direction, v[f].direction,
                          v[(f + 1) % n].direction)) {
                return std::pair{std::min(e, f), std::max(e, f)};
            }
        }
        open.push_back(k);
    }
    return std::nullopt;
}

} // namespace

double angle_between(const Vec3& a, const Vec3& b) noexcept {
    return dmath::atan2(dmath::length(dmath::cross(a, b)), dmath::dot(a, b));
}

Result<SurfaceLoop> SurfaceLoop::create(std::vector<Vertex> vertices) {
    if (vertices.size() < 3) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("a surface loop needs three vertices, not {}", vertices.size()));
    }
    if (vertices.size() > UINT32_MAX) {
        return make_error(ErrorCode::InvalidArgument, "a surface loop has too many vertices");
    }
    for (std::size_t i = 0; i < vertices.size(); ++i) {
        const Vertex& v = vertices[i];
        const Vec3& d = v.direction;
        const bool finite = std::isfinite(d.x) && std::isfinite(d.y) && std::isfinite(d.z);
        if (!finite || std::abs(dmath::length(d) - 1.0) > unit_tolerance) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("surface loop vertex {} is not a unit vector", i));
        }
        if (!std::isfinite(v.width) || v.width <= 0.0) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("surface loop vertex {} has width {}", i, v.width));
        }
        const double arc = angle_between(d, vertices[(i + 1) % vertices.size()].direction);
        if (arc < degenerate_angle || arc > std::numbers::pi - degenerate_angle) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("surface loop arc {} is degenerate", i));
        }
    }
    if (const auto crossing = first_crossing(vertices)) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("surface loop arcs {} and {} cross", crossing->first, crossing->second));
    }
    return SurfaceLoop(std::move(vertices));
}

SurfaceLoop::SurfaceLoop(std::vector<Vertex> vertices) : vertices_(std::move(vertices)) {
    const std::size_t n = vertices_.size();
    normals_.reserve(n);
    Vec3 sum;
    double turning = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& a = vertices_[i].direction;
        const Vec3& b = vertices_[(i + 1) % n].direction;
        normals_.push_back(dmath::normalized(dmath::cross(a, b)));
        max_width_ = std::max(max_width_, vertices_[i].width);
        sum = sum + a;
        turning += turn(vertices_[(i + n - 1) % n].direction, a, b);
    }
    // Gauss-Bonnet for a geodesic polygon.
    area_ = std::clamp((2.0 * std::numbers::pi) - turning, 0.0, 4.0 * std::numbers::pi);

    cap_angle_ = std::numbers::pi;
    const double length = dmath::length(sum);
    if (length > unit_tolerance) {
        cap_centre_ = sum * (1.0 / length);
        double widest = 0.0;
        for (const Vertex& v : vertices_) {
            widest = std::max(widest, angle_between(cap_centre_, v.direction));
        }
        // Under a hemisphere a cap is convex, so it holds every arc between its vertices, and an
        // enclosed region smaller than a hemisphere is the part inside it.
        if (widest < 0.5 * std::numbers::pi && area_ < 2.0 * std::numbers::pi) {
            cap_angle_ = widest;
        }
    } else {
        cap_centre_ = Vec3{.x = 0.0, .y = 0.0, .z = 1.0};
    }
}

SurfaceLoop::EdgePoint SurfaceLoop::edge_point(std::size_t e, const Vec3& q) const {
    const Vec3& a = vertices_[e].direction;
    const Vec3& b = vertices_[(e + 1) % vertices_.size()].direction;
    const Vec3& n = normals_[e];
    const double height = dmath::dot(q, n);
    const Vec3 flat = q - (n * height);
    // Within the arc when the projection lies between its ends, seen about the normal.
    const bool past_a = dmath::dot(dmath::cross(a, flat), n) >= 0.0;
    const bool before_b = dmath::dot(dmath::cross(flat, b), n) >= 0.0;
    if (past_a && before_b && dmath::length(flat) > 0.0) {
        const double span = angle_between(a, b);
        const double along = std::clamp(angle_between(a, dmath::normalized(flat)) / span, 0.0, 1.0);
        return {.angle = dmath::atan2(std::abs(height), dmath::length(flat)), .along = along};
    }
    const double to_a = angle_between(q, a);
    const double to_b = angle_between(q, b);
    return to_b < to_a ? EdgePoint{.angle = to_b, .along = 1.0}
                       : EdgePoint{.angle = to_a, .along = 0.0};
}

double SurfaceLoop::edge_angle(std::size_t e, const Vec3& q) const {
    WS_ASSERT(e < vertices_.size(), "edge outside the loop");
    return edge_point(e, q).angle;
}

// Inside or not follows from the nearest feature: the side of the nearest edge, or at a vertex
// the sides of both edges meeting there, together for a convex corner and either for a reflex
// one.
SurfaceLoop::Nearest SurfaceLoop::classify(const Vec3& q, std::size_t edge,
                                           const EdgePoint& at) const {
    const std::size_t n = vertices_.size();
    const double width = vertices_[edge].width +
                         (at.along * (vertices_[(edge + 1) % n].width - vertices_[edge].width));
    bool inside = false;
    if (at.along > 0.0 && at.along < 1.0) {
        inside = dmath::dot(q, normals_[edge]) > 0.0;
    } else {
        const std::size_t v = at.along >= 1.0 ? (edge + 1) % n : edge;
        const std::size_t before = (v + n - 1) % n;
        const bool left_of_in = dmath::dot(q, normals_[before]) > 0.0;
        const bool left_of_out = dmath::dot(q, normals_[v]) > 0.0;
        const bool convex = dmath::dot(normals_[before], vertices_[(v + 1) % n].direction) > 0.0;
        inside = convex ? (left_of_in && left_of_out) : (left_of_in || left_of_out);
    }
    return {.signed_angle = inside ? -at.angle : at.angle, .width = width};
}

SurfaceLoop::Nearest SurfaceLoop::nearest(const Vec3& q) const {
    std::size_t best = 0;
    EdgePoint best_point = edge_point(0, q);
    for (std::size_t e = 1; e < vertices_.size(); ++e) {
        const EdgePoint p = edge_point(e, q);
        if (p.angle < best_point.angle) {
            best = e;
            best_point = p;
        }
    }
    return classify(q, best, best_point);
}

SurfaceLoop::Nearest SurfaceLoop::nearest(const Vec3& q,
                                          std::span<const std::uint32_t> edges) const {
    WS_ASSERT(!edges.empty(), "nearest among no edges");
    std::size_t best = edges.front();
    EdgePoint best_point = edge_point(best, q);
    for (const std::uint32_t e : edges.subspan(1)) {
        const EdgePoint p = edge_point(e, q);
        // Ties go to the lower edge, as when every edge is searched.
        if (p.angle < best_point.angle || (p.angle == best_point.angle && e < best)) {
            best = e;
            best_point = p;
        }
    }
    return classify(q, best, best_point);
}

std::vector<std::uint32_t> SurfaceLoop::edges_within(const Vec3& q, double angle) const {
    std::vector<std::uint32_t> edges;
    for (std::size_t e = 0; e < vertices_.size(); ++e) {
        if (edge_point(e, q).angle <= angle) {
            edges.push_back(static_cast<std::uint32_t>(e));
        }
    }
    return edges;
}

} // namespace ws::model
