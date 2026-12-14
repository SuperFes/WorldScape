#include <ws/model/evaluate.hpp>

#include "overloaded.hpp"

#include <ws/dmath/vec3.hpp>
#include <ws/noise/fractal.hpp>

#include <algorithm>
#include <cmath>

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

} // namespace

FieldSample evaluate(std::span<const Operation> ops, const Vec3& p, double spacing) {
    FieldSample s;
    for (const Operation& op : ops) {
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
            },
            op);
    }
    return b;
}

} // namespace ws::model
