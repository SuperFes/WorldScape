#include <ws/model/operation.hpp>

#include "overloaded.hpp"

#include <cmath>

namespace ws::model {

using detail::Overloaded;

namespace {

bool non_negative(double v) noexcept {
    return std::isfinite(v) && v >= 0.0;
}

bool positive(double v) noexcept {
    return std::isfinite(v) && v > 0.0;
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
                      },
                      op);
}

double reach(const Operation& op) {
    return std::visit(Overloaded{
                          // A blended seam moves surfaces by up to 1.25 times its radius.
                          [](const ShapeOp& o) { return 1.25 * o.blend; },
                          [](const Displace& o) { return o.amplitude; },
                          [](const Paint&) { return 0.0; },
                      },
                      op);
}

} // namespace ws::model
