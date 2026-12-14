#include <ws/model/operation.hpp>

#include "overloaded.hpp"

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>

namespace ws::model {

using detail::Overloaded;

namespace {

bool non_negative(double v) noexcept {
    return std::isfinite(v) && v >= 0.0;
}

bool positive(double v) noexcept {
    return std::isfinite(v) && v > 0.0;
}

// The shell the uplift acts in, cut to the cap around its loop widened by the widest easing: on
// each axis, the farthest any direction in the cap reaches, at whichever end of the shell is
// farther along it.
Box uplift_influence(const Uplift& o) {
    const SurfaceLoop& loop = *o.loop;
    const double cap = loop.cap_angle() + (loop.max_width() / o.reference_radius);
    if (loop.cap_angle() >= std::numbers::pi || cap >= std::numbers::pi) {
        return Box::everywhere();
    }
    const double inner = std::max(o.reference_radius - (2.0 * o.band), 0.0);
    const double outer = o.reference_radius + (2.0 * o.band);
    const Vec3& c = loop.cap_centre();
    const auto axis = [&](double toward) {
        const double angle = dmath::acos(std::clamp(toward, -1.0, 1.0));
        const double most = dmath::cos(std::max(angle - cap, 0.0));
        const double least = dmath::cos(std::min(angle + cap, std::numbers::pi));
        return Interval{.lo = least <= 0.0 ? outer * least : inner * least,
                        .hi = most >= 0.0 ? outer * most : inner * most};
    };
    const Interval x = axis(c.x);
    const Interval y = axis(c.y);
    const Interval z = axis(c.z);
    return Box{.min = {.x = x.lo, .y = y.lo, .z = z.lo}, .max = {.x = x.hi, .y = y.hi, .z = z.hi}};
}

} // namespace

bool is_valid(const Operation& op) {
    return std::visit(Overloaded{
                          [](const ShapeOp& o) {
                              const bool known = o.combine == Combine::Add ||
                                                 o.combine == Combine::Subtract ||
                                                 o.combine == Combine::Intersect;
                              const bool solid =
                                  o.combine != Combine::Add || o.material != terrain::material_none;
                              return known && solid && is_valid(o.shape) && non_negative(o.blend);
                          },
                          [](const Displace& o) {
                              const bool known =
                                  (o.anchor == Anchor::Surface || o.anchor == Anchor::Volume) &&
                                  (o.pattern == Pattern::Rolling || o.pattern == Pattern::Ridged);
                              return known && non_negative(o.amplitude) && positive(o.wavelength) &&
                                     o.octaves >= 1 && o.octaves <= 32 && positive(o.gain) &&
                                     o.gain <= 1.0 && positive(o.reference_radius);
                          },
                          [](const Paint& o) {
                              return is_valid(o.shape) && o.material != terrain::material_none;
                          },
                          [](const Uplift& o) {
                              return o.loop != nullptr && std::isfinite(o.height) &&
                                     positive(o.reference_radius) && positive(o.band);
                          },
                      },
                      op);
}

Box influence(const Operation& op) {
    return std::visit(Overloaded{
                          [](const ShapeOp& o) {
                              // A blended seam reaches `blend` beyond the shape and sinks
                              // by up to a quarter of it on top.
                              return o.combine == Combine::Intersect
                                         ? Box::everywhere()
                                         : bounds(o.shape).expanded(1.25 * o.blend);
                          },
                          [](const Displace&) { return Box::everywhere(); },
                          [](const Paint& o) { return bounds(o.shape); },
                          [](const Uplift& o) { return uplift_influence(o); },
                      },
                      op);
}

double reach(const Operation& op) {
    return std::visit(Overloaded{
                          // A blended seam moves surfaces by up to 1.25 times its radius.
                          [](const ShapeOp& o) { return 1.25 * o.blend; },
                          [](const Displace& o) { return o.amplitude; },
                          [](const Paint&) { return 0.0; },
                          [](const Uplift& o) { return std::abs(o.height); },
                      },
                      op);
}

} // namespace ws::model
