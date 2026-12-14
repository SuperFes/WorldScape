#include <ws/model/shape.hpp>

#include "overloaded.hpp"

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cmath>

namespace ws::model {

namespace {

using detail::Overloaded;

bool finite(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

double segment_distance(const Vec3& a, const Vec3& b, const Vec3& p) noexcept {
    const Vec3 ab = b - a;
    const double length2 = dmath::dot(ab, ab);
    const double t = length2 > 0.0 ? std::clamp(dmath::dot(p - a, ab) / length2, 0.0, 1.0) : 0.0;
    return dmath::length(p - (a + (ab * t)));
}

Vec3 centre_of(const Box& box) noexcept {
    return (box.min + box.max) * 0.5;
}

double half_diagonal(const Box& box) noexcept {
    return 0.5 * dmath::length(box.max - box.min);
}

// Distance from p to the nearest and farthest points of the box.
Interval point_box_range(const Vec3& p, const Box& box) noexcept {
    const auto axis = [](double v, double lo, double hi) {
        const double near = std::max({lo - v, 0.0, v - hi});
        const double far = std::max(v - lo, hi - v);
        return std::pair{near, far};
    };
    const auto [nx, fx] = axis(p.x, box.min.x, box.max.x);
    const auto [ny, fy] = axis(p.y, box.min.y, box.max.y);
    const auto [nz, fz] = axis(p.z, box.min.z, box.max.z);
    return Interval{.lo = dmath::sqrt((nx * nx) + (ny * ny) + (nz * nz)),
                    .hi = dmath::sqrt((fx * fx) + (fy * fy) + (fz * fz))};
}

} // namespace

bool Box::is_everywhere() const noexcept {
    return std::isinf(min.x) && std::isinf(max.x);
}

bool Box::intersects(const Box& o) const noexcept {
    return min.x <= o.max.x && o.min.x <= max.x && min.y <= o.max.y && o.min.y <= max.y &&
           min.z <= o.max.z && o.min.z <= max.z;
}

Box Box::expanded(double margin) const noexcept {
    const Vec3 m{.x = margin, .y = margin, .z = margin};
    return Box{.min = min - m, .max = max + m};
}

double distance(const Shape& shape, const Vec3& p) {
    return std::visit(
        Overloaded{
            [&](const Sphere& s) { return dmath::length(p - s.centre) - s.radius; },
            [&](const Capsule& c) { return segment_distance(c.a, c.b, p) - c.radius; },
        },
        shape);
}

Box bounds(const Shape& shape) {
    return std::visit(Overloaded{
                          [](const Sphere& s) {
                              return Box{.min = s.centre, .max = s.centre}.expanded(s.radius);
                          },
                          [](const Capsule& c) {
                              const Vec3 lo{.x = std::min(c.a.x, c.b.x),
                                            .y = std::min(c.a.y, c.b.y),
                                            .z = std::min(c.a.z, c.b.z)};
                              const Vec3 hi{.x = std::max(c.a.x, c.b.x),
                                            .y = std::max(c.a.y, c.b.y),
                                            .z = std::max(c.a.z, c.b.z)};
                              return Box{.min = lo, .max = hi}.expanded(c.radius);
                          },
                      },
                      shape);
}

Interval distance_range(const Shape& shape, const Box& box) {
    return std::visit(Overloaded{
                          [&](const Sphere& s) {
                              const Interval r = point_box_range(s.centre, box);
                              return Interval{.lo = r.lo - s.radius, .hi = r.hi - s.radius};
                          },
                          // Distance to a segment is 1-Lipschitz, so it stays within half the box's
                          // diagonal of its value at the box's centre.
                          [&](const Capsule& c) {
                              const double middle = segment_distance(c.a, c.b, centre_of(box));
                              const double reach = half_diagonal(box);
                              return Interval{.lo = std::max(middle - reach, 0.0) - c.radius,
                                              .hi = middle + reach - c.radius};
                          },
                      },
                      shape);
}

bool is_valid(const Shape& shape) {
    return std::visit(Overloaded{
                          [](const Sphere& s) {
                              return finite(s.centre) && std::isfinite(s.radius) && s.radius > 0.0;
                          },
                          [](const Capsule& c) {
                              return finite(c.a) && finite(c.b) && std::isfinite(c.radius) &&
                                     c.radius > 0.0;
                          },
                      },
                      shape);
}

} // namespace ws::model
