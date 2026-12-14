#include <ws/model/evaluate.hpp>

#include "overloaded.hpp"

#include <ws/dmath/math.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/noise/fractal.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <optional>

namespace ws::model {

using detail::Overloaded;

namespace {

// Quadratic smooth minimum: within `k` of each other the two surfaces round into one, sinking by
// at most k / 4 at the seam.
double smooth_min(double a, double b, double k) noexcept {
    if (k <= 0.0) {
        return std::min(a, b);
    }
    const double h = std::max(k - std::abs(a - b), 0.0) / k;
    return std::min(a, b) - (h * h * k * 0.25);
}

double smooth_max(double a, double b, double k) noexcept {
    return -smooth_min(-a, -b, k);
}

noise::Fractal fractal_of(const Displace& d) noexcept {
    return noise::Fractal{
        .octaves = d.octaves, .frequency = 1.0 / d.wavelength, .lacunarity = 2.0, .gain = d.gain};
}

// Largest and smallest height a displacement can add.
Interval height_range(const Displace& d) noexcept {
    return d.pattern == Pattern::Ridged ? Interval{.lo = 0.0, .hi = d.amplitude}
                                        : Interval{.lo = -d.amplitude, .hi = d.amplitude};
}

double height(const Displace& d, const Vec3& p, double spacing) noexcept {
    const Vec3 q = d.anchor == Anchor::Surface ? dmath::normalized(p) * d.reference_radius : p;
    const noise::Fractal fractal = fractal_of(d);
    const double cutoff = spacing > 0.0 ? 0.5 / spacing : noise::no_cutoff;
    const double scale = d.amplitude / noise::amplitude_bound(fractal);
    if (d.pattern == Pattern::Ridged) {
        return scale * noise::ridged(d.seed, fractal, q.x, q.y, q.z, cutoff);
    }
    return scale * noise::fbm(d.seed, fractal, q.x, q.y, q.z, cutoff);
}

double smoothstep(double t) noexcept {
    return t * t * (3.0 - (2.0 * t));
}

// Full within the band of the reference radius, easing out to nothing over a second band.
double band_weight(const Uplift& o, double r) noexcept {
    const double off = std::abs(r - o.reference_radius);
    if (off <= o.band) {
        return 1.0;
    }
    if (off >= 2.0 * o.band) {
        return 0.0;
    }
    return smoothstep((2.0 * o.band - off) / o.band);
}

// Angular radius of the cone from the planet's centre holding the box, pi when it holds the
// centre, with a margin for rounding.
double cone_angle(const Box& box, const Vec3& centre) noexcept {
    const double half = 0.5 * dmath::length(box.max - box.min);
    const double out = dmath::length(centre);
    if (!(out > half) || !std::isfinite(half)) {
        return std::numbers::pi;
    }
    return dmath::atan2(half, std::sqrt((out * out) - (half * half))) + 1e-9;
}

Evaluator::UpliftRegion prepare(const Uplift& o, const Box& region) {
    const SurfaceLoop& loop = *o.loop;
    const Vec3 middle = (region.min + region.max) * 0.5;
    const double cone = cone_angle(region, middle);
    if (cone >= std::numbers::pi) {
        std::vector<std::uint32_t> all(loop.edge_count());
        for (std::size_t e = 0; e < all.size(); ++e) {
            all[e] = static_cast<std::uint32_t>(e);
        }
        return {.settled = false, .inside = false, .edges = std::move(all)};
    }
    const Vec3 axis = dmath::normalized(middle);
    const SurfaceLoop::Nearest from_axis = loop.nearest(axis);
    const double gap = std::abs(from_axis.signed_angle);
    // Farther than the widest easing from every point of the region: inside or out throughout.
    if (gap - cone > loop.max_width() / o.reference_radius) {
        return {.settled = true, .inside = from_axis.signed_angle < 0.0, .edges = {}};
    }
    // No point in the cone is farther than gap + cone from the loop, so its nearest edge lies
    // within gap + 2 cone of the axis.
    return {.settled = false,
            .inside = false,
            .edges = loop.edges_within(axis, gap + (2.0 * cone) + 1e-9)};
}

double uplift_height(const Uplift& o, const Evaluator::UpliftRegion& region, const Vec3& p) {
    const double r = dmath::length(p);
    const double weight = band_weight(o, r);
    if (weight == 0.0) {
        return 0.0;
    }
    double ease = 0.0;
    if (region.settled) {
        ease = region.inside ? 1.0 : 0.0;
    } else {
        const SurfaceLoop::Nearest n = o.loop->nearest(dmath::normalized(p), region.edges);
        const double t =
            std::clamp(0.5 - ((n.signed_angle * o.reference_radius) / n.width), 0.0, 1.0);
        ease = smoothstep(t);
    }
    return o.height * ease * weight;
}

} // namespace

FieldSample evaluate(std::span<const Operation> ops, const Vec3& p, double spacing) {
    return Evaluator(ops, Box{.min = p, .max = p})(p, spacing);
}

Evaluator::Evaluator(std::span<const Operation> ops, const Box& region)
    : ops_(ops.begin(), ops.end()) {
    regions_.reserve(ops_.size());
    for (const Operation& op : ops_) {
        const auto* uplift = std::get_if<Uplift>(&op);
        regions_.push_back(uplift != nullptr ? std::optional{prepare(*uplift, region)}
                                             : std::nullopt);
    }
}

FieldSample Evaluator::operator()(const Vec3& p, double spacing) const {
    FieldSample s;
    for (std::size_t i = 0; i < ops_.size(); ++i) {
        const Operation& op = ops_[i];
        std::visit(Overloaded{
                       [&](const ShapeOp& o) {
                           const double d = distance(o.shape, p);
                           switch (o.combine) {
                           case Combine::Add:
                               if (d <= 0.0 || d < s.distance) {
                                   s.material = o.material;
                               }
                               s.distance = smooth_min(s.distance, d, o.blend);
                               break;
                           case Combine::Subtract:
                               s.distance = smooth_max(s.distance, -d, o.blend);
                               break;
                           case Combine::Intersect:
                               s.distance = smooth_max(s.distance, d, o.blend);
                               break;
                           }
                       },
                       [&](const Displace& o) { s.distance -= height(o, p, spacing); },
                       [&](const Paint& o) {
                           if (distance(o.shape, p) <= 0.0) {
                               s.material = o.material;
                           }
                       },
                       [&](const Uplift& o) { s.distance -= uplift_height(o, *regions_[i], p); },
                   },
                   op);
    }
    return s;
}

FieldBound bound(std::span<const Operation> ops, const Box& box) {
    FieldBound b{.distance = {.lo = far_away, .hi = far_away}, .material = terrain::material_none};
    for (const Operation& op : ops) {
        Interval& f = b.distance;
        std::visit(
            Overloaded{
                [&](const ShapeOp& o) {
                    const Interval r = distance_range(o.shape, box);
                    const double seam = o.blend * 0.25;
                    switch (o.combine) {
                    case Combine::Add:
                        if (r.hi <= 0.0 || r.hi < f.lo) {
                            b.material = o.material;
                        } else if (r.lo <= 0.0 || r.lo < f.hi) {
                            b.material.reset();
                        }
                        f = Interval{.lo = std::min(f.lo, r.lo) - seam, .hi = std::min(f.hi, r.hi)};
                        break;
                    case Combine::Subtract:
                        f = Interval{.lo = std::max(f.lo, -r.hi),
                                     .hi = std::max(f.hi, -r.lo) + seam};
                        break;
                    case Combine::Intersect:
                        f = Interval{.lo = std::max(f.lo, r.lo), .hi = std::max(f.hi, r.hi) + seam};
                        break;
                    }
                },
                [&](const Displace& o) {
                    const Interval h = height_range(o);
                    f = Interval{.lo = f.lo - h.hi, .hi = f.hi - h.lo};
                },
                [&](const Paint& o) {
                    const Interval r = distance_range(o.shape, box);
                    if (r.hi <= 0.0) {
                        b.material = o.material;
                    } else if (r.lo <= 0.0) {
                        b.material.reset();
                    }
                },
                [&](const Uplift& o) {
                    if (influence(o).intersects(box)) {
                        f = Interval{.lo = f.lo - std::max(o.height, 0.0),
                                     .hi = f.hi - std::min(o.height, 0.0)};
                    }
                },
            },
            op);
    }
    return b;
}

} // namespace ws::model
