#include <ws/model/operation.hpp>

#include "overloaded.hpp"

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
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

// The shell from `inner` to `outer` about the centre, cut to a cap: on each axis, the farthest
// any direction in the cap reaches, at whichever end of the shell is farther along it. The whole
// shell for a cap of half a turn or more.
Box shell_influence(const Vec3& c, double cap, double inner, double outer) {
    const Box whole{.min = {.x = -outer, .y = -outer, .z = -outer},
                    .max = {.x = outer, .y = outer, .z = outer}};
    if (cap >= std::numbers::pi) {
        return whole;
    }
    inner = std::max(inner, 0.0);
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

// The shell cut to the cap around a loop widened by its widest vertex and `margin` metres more.
Box shell_influence(const SurfaceLoop* loop, double reference_radius, double inner, double outer,
                    double margin = 0.0) {
    if (loop == nullptr || loop->cap_angle() >= std::numbers::pi) {
        return shell_influence(Vec3{}, std::numbers::pi, inner, outer);
    }
    return shell_influence(loop->cap_centre(),
                           loop->cap_angle() + ((loop->max_width() + margin) / reference_radius),
                           inner, outer);
}

bool valid_warp(const Warp& w) {
    return non_negative(w.amplitude) && positive(w.wavelength) && w.octaves >= 1 && w.octaves <= 32;
}

// The shell cut to the cap around a course widened by its widest vertex.
Box shell_influence(const SurfacePath& course, double reference_radius, double inner,
                    double outer) {
    const double cap = course.cap_angle() >= std::numbers::pi
                           ? std::numbers::pi
                           : course.cap_angle() + (course.max_width() / reference_radius);
    return shell_influence(course.cap_centre(), cap, inner, outer);
}

bool valid_valley(const Valley& o) {
    if (o.course == nullptr || o.sections == nullptr ||
        o.sections->size() != o.course->vertices().size() || !positive(o.reference_radius) ||
        !std::isfinite(o.top_radius)) {
        return false;
    }
    for (std::size_t i = 0; i < o.sections->size(); ++i) {
        const ValleySection& s = (*o.sections)[i];
        if (!positive(s.bed_radius) || !(s.bed_radius < o.top_radius) || !non_negative(s.floor) ||
            !(s.floor < o.course->vertices()[i].width) || !non_negative(s.rise)) {
            return false;
        }
    }
    return true;
}

bool valid_hollow(const Hollow& o) {
    if (o.course == nullptr || o.sections == nullptr ||
        o.sections->size() != o.course->vertices().size() || !positive(o.reference_radius) ||
        !positive(o.band)) {
        return false;
    }
    for (std::size_t i = 0; i < o.sections->size(); ++i) {
        const HollowSection& s = (*o.sections)[i];
        if (!non_negative(s.depth) || !non_negative(s.floor) ||
            !(s.floor < o.course->vertices()[i].width)) {
            return false;
        }
    }
    return true;
}

double deepest(const Hollow& o) {
    double most = 0.0;
    for (const HollowSection& s : *o.sections) {
        most = std::max(most, s.depth);
    }
    return most;
}

double lowest_bed(const Valley& o) {
    double lowest = o.top_radius;
    for (const ValleySection& s : *o.sections) {
        lowest = std::min(lowest, s.bed_radius);
    }
    return lowest;
}

bool valid_ramp(std::span<const RampStop> ramp) noexcept {
    if (ramp.size() > max_ramp_stops) {
        return false;
    }
    for (std::size_t i = 0; i < ramp.size(); ++i) {
        const RampStop& stop = ramp[i];
        if (!std::isfinite(stop.height) || !non_negative(stop.scale) || stop.scale > 1.0) {
            return false;
        }
        if (i > 0 && !(ramp[i - 1].height < stop.height)) {
            return false;
        }
    }
    return true;
}

// Ground displaced by a ramped amount keeps its order where the ramp changes by under one over
// the amplitude's height; by at most a half it is stretched no more than twice over.
bool keeps_order(const Displace& o) noexcept {
    if (o.anchor != Anchor::Surface || o.ramp.size() < 2) {
        return true;
    }
    for (auto hi = std::next(o.ramp.begin()); hi < o.ramp.end(); ++hi) {
        const RampStop& lo = *std::prev(hi);
        if (std::abs(hi->scale - lo.scale) * o.amplitude > 0.5 * (hi->height - lo.height)) {
            return false;
        }
    }
    return true;
}

} // namespace

double ramp_scale(std::span<const RampStop> ramp, double height) noexcept {
    if (ramp.empty()) {
        return 1.0;
    }
    if (!(height > ramp.front().height)) {
        return ramp.front().scale;
    }
    if (height >= ramp.back().height) {
        return ramp.back().scale;
    }
    const auto above = std::ranges::upper_bound(ramp, height, {}, &RampStop::height);
    const RampStop& hi = *above;
    const RampStop& lo = *(above - 1);
    const double t = (height - lo.height) / (hi.height - lo.height);
    return lo.scale + ((hi.scale - lo.scale) * t);
}

bool is_valid(const Operation& op) {
    return std::visit(
        Overloaded{
            [](const ShapeOp& o) {
                const bool known = o.combine == Combine::Add || o.combine == Combine::Subtract ||
                                   o.combine == Combine::Intersect;
                const bool solid =
                    o.combine != Combine::Add || o.material != terrain::material_none;
                return known && solid && is_valid(o.shape) && non_negative(o.blend);
            },
            [](const Displace& o) {
                const bool known = (o.anchor == Anchor::Surface || o.anchor == Anchor::Volume) &&
                                   (o.pattern == Pattern::Rolling || o.pattern == Pattern::Ridged);
                return known && non_negative(o.amplitude) && positive(o.wavelength) &&
                       o.octaves >= 1 && o.octaves <= 32 && positive(o.gain) && o.gain <= 1.0 &&
                       positive(o.reference_radius) && valid_ramp(o.ramp) && keeps_order(o) &&
                       valid_warp(o.warp) &&
                       (o.warp.amplitude == 0.0 || o.anchor == Anchor::Surface);
            },
            [](const Paint& o) {
                return is_valid(o.shape) && o.material != terrain::material_none;
            },
            [](const Uplift& o) {
                // The band fades steeply enough at most to stretch the ground four times over.
                return o.loop != nullptr && std::isfinite(o.height) &&
                       positive(o.reference_radius) && positive(o.band) &&
                       std::abs(o.height) <= 0.5 * o.band && valid_warp(o.warp);
            },
            [](const SurfacePaint& o) {
                return (o.loop == nullptr || o.course == nullptr) &&
                       o.material != terrain::material_none && non_negative(o.depth) &&
                       positive(o.reference_radius) && positive(o.band) && positive(o.wavelength) &&
                       o.octaves >= 1 && o.octaves <= 32;
            },
            [](const Valley& o) { return valid_valley(o); },
            [](const Hollow& o) { return valid_hollow(o); },
            [](const Erode& o) {
                return non_negative(o.amplitude) && positive(o.wavelength) && o.octaves >= 1 &&
                       o.octaves <= 32 && positive(o.gain) && o.gain <= 1.0 &&
                       positive(o.full_slope) && std::isfinite(o.foot_height) &&
                       std::isfinite(o.peak_height) && o.foot_height < o.peak_height &&
                       positive(o.reference_radius) && valid_ramp(o.ramp);
            },
        },
        op);
}

Box influence(const Operation& op) {
    return std::visit(
        Overloaded{
            [](const ShapeOp& o) {
                // A blended seam reaches `blend` beyond the shape and sinks
                // by up to a quarter of it on top.
                return o.combine == Combine::Intersect ? Box::everywhere()
                                                       : bounds(o.shape).expanded(1.25 * o.blend);
            },
            [](const Displace&) { return Box::everywhere(); },
            [](const Erode&) { return Box::everywhere(); },
            [](const Paint& o) { return bounds(o.shape); },
            [](const Uplift& o) {
                return shell_influence(o.loop.get(), o.reference_radius,
                                       o.reference_radius - (2.0 * o.band),
                                       o.reference_radius + (2.0 * o.band), o.warp.amplitude);
            },
            [](const SurfacePaint& o) {
                const double inner = o.reference_radius - o.band;
                const double outer = o.reference_radius + o.band;
                if (o.course != nullptr) {
                    return shell_influence(*o.course, o.reference_radius, inner, outer);
                }
                return shell_influence(o.loop.get(), o.reference_radius, inner, outer);
            },
            [](const Valley& o) {
                return shell_influence(*o.course, o.reference_radius, lowest_bed(o), o.top_radius);
            },
            [](const Hollow& o) {
                return shell_influence(*o.course, o.reference_radius, o.reference_radius - o.band,
                                       o.reference_radius + o.band);
            },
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
                          [](const SurfacePaint&) { return 0.0; },
                          // Like any cut without a blend: it moves no surface outside its shape.
                          [](const Valley&) { return 0.0; },
                          [](const Hollow& o) { return deepest(o); },
                          [](const Erode& o) { return o.amplitude; },
                      },
                      op);
}

double erosion_step(const Erode& op, double spacing) {
    // Fine enough to follow the valleys its largest gullies run into, coarse enough to ignore the
    // detail they cut across; doubled until no finer than the samples. Its octaves all vanish
    // once the samples are half its wavelength apart, where the step reaches that half.
    const double largest = op.wavelength / 2.0;
    if (!(spacing < largest)) {
        return 0.0;
    }
    double step = op.wavelength / 8.0;
    while (step < spacing) {
        step *= 2.0;
    }
    return step;
}

double lookaround(const Operation& op, double spacing) {
    // A point reads the lattice points within one and a half steps along each axis.
    const auto* erode = std::get_if<Erode>(&op);
    return erode != nullptr ? 1.5 * std::numbers::sqrt3 * erosion_step(*erode, spacing) : 0.0;
}

std::vector<double> lookarounds(std::span<const Operation> ops, double spacing) {
    std::vector<double> out(ops.size(), 0.0);
    // An erosion samples the operations before it on its lattice, no finer than its own samples:
    // an earlier erosion then reads as far as the coarsest spacing it can be sampled at, short of
    // where its gullies all vanish.
    double coarsest = spacing;
    for (std::size_t i = ops.size(); i-- > 0;) {
        const auto* erode = std::get_if<Erode>(&ops[i]);
        const double vanishing = erode != nullptr ? erode->wavelength / 2.0 : 0.0;
        if (!(spacing < vanishing)) {
            continue;
        }
        const double at = std::min(coarsest, std::nextafter(vanishing, 0.0));
        out[i] = lookaround(ops[i], at);
        coarsest = std::max(coarsest, erosion_step(*erode, at));
    }
    return out;
}

} // namespace ws::model
