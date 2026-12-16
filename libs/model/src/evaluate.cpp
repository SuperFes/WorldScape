#include <ws/model/evaluate.hpp>

#include "overloaded.hpp"

#include <ws/core/assert.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/noise/erosion.hpp>
#include <ws/noise/fractal.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <optional>
#include <ranges>
#include <span>
#include <unordered_map>
#include <utility>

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

// The direction `w` moves `direction` to on a sphere of `reference_radius`, by at most its
// amplitude, keeping only octaves the spacing can show.
Vec3 warped(const Warp& w, const Vec3& direction, double reference_radius, double spacing) {
    if (w.amplitude == 0.0) {
        return direction;
    }
    const Vec3 q = direction * reference_radius;
    const noise::Fractal fractal{
        .octaves = w.octaves, .frequency = 1.0 / w.wavelength, .lacunarity = 2.0, .gain = 0.5};
    const double cutoff = spacing > 0.0 ? 0.5 / spacing : noise::no_cutoff;
    // Three independent noises, one per axis, each within the bound; their vector is no longer
    // than the bound times the square root of three.
    const double scale = w.amplitude / (noise::amplitude_bound(fractal) * std::numbers::sqrt3);
    const Vec3 move{.x = noise::fbm(w.seed, fractal, q.x, q.y, q.z, cutoff),
                    .y = noise::fbm(w.seed + 1, fractal, q.x, q.y, q.z, cutoff),
                    .z = noise::fbm(w.seed + 2, fractal, q.x, q.y, q.z, cutoff)};
    const Vec3 along = move - (direction * dmath::dot(move, direction));
    return dmath::normalized(q + (along * scale));
}

double height(const Displace& d, const Vec3& p, double spacing) noexcept {
    const Vec3 q =
        d.anchor == Anchor::Surface
            ? warped(d.warp, dmath::normalized(p), d.reference_radius, spacing) * d.reference_radius
            : p;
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

// Rises from 0 to 1 with a slope that climbs straight to its peak midway and falls straight back,
// so ramps overlapping by half their width add up to an even incline.
double incline(double t) noexcept {
    return t < 0.5 ? 2.0 * t * t : 1.0 - (2.0 * (1.0 - t) * (1.0 - t));
}

// Uplift weight at `off` metres from the reference radius: full within the band, easing out to
// nothing over a second band.
double band_weight_at(const Uplift& o, double off) noexcept {
    if (off <= o.band) {
        return 1.0;
    }
    if (off >= 2.0 * o.band) {
        return 0.0;
    }
    return smoothstep((2.0 * o.band - off) / o.band);
}

double band_weight(const Uplift& o, double r) noexcept {
    return band_weight_at(o, std::abs(r - o.reference_radius));
}

// Distances from the planet's centre spanned by the box.
Interval radial_range(const Box& box) noexcept {
    const auto nearest = [](double lo, double hi) { return std::clamp(0.0, lo, hi); };
    const auto farthest = [](double lo, double hi) { return std::max(std::abs(lo), std::abs(hi)); };
    return {.lo = dmath::length(Vec3{.x = nearest(box.min.x, box.max.x),
                                     .y = nearest(box.min.y, box.max.y),
                                     .z = nearest(box.min.z, box.max.z)}),
            .hi = dmath::length(Vec3{.x = farthest(box.min.x, box.max.x),
                                     .y = farthest(box.min.y, box.max.y),
                                     .z = farthest(box.min.z, box.max.z)})};
}

// Margin on every cone for rounding in the directions of points in it.
constexpr double cone_margin = 1e-9;

// The sector holding the box: the cone about the direction of its middle through its farthest
// corner. A cone under a quarter turn is convex, so holding the corners it holds the box.
Sector sector_of(const Box& box) noexcept {
    Sector s{.axis = {.z = 1.0}, .cone = std::numbers::pi, .radii = radial_range(box)};
    const Vec3 middle = (box.min + box.max) * 0.5;
    const double out = dmath::length(middle);
    if (!std::isfinite(out) || !(out > 0.0)) {
        return s;
    }
    s.axis = middle * (1.0 / out);
    double cone = 0.0;
    for (int i = 0; i < 8; ++i) {
        const Vec3 corner{.x = (i & 1) != 0 ? box.max.x : box.min.x,
                          .y = (i & 2) != 0 ? box.max.y : box.min.y,
                          .z = (i & 4) != 0 ? box.max.z : box.min.z};
        if (!(dmath::dot(corner, s.axis) > 0.0)) {
            return s;
        }
        cone = std::max(cone, angle_between(s.axis, corner));
    }
    s.cone = cone;
    return s;
}

// The box holding the sector. A direction within the cone lies no farther from the axis than the
// cone's angle, along every coordinate.
Box box_of(const Sector& s) noexcept {
    const double reach = std::min(s.cone, 2.0);
    const auto span = [&](double a) {
        const double lo = std::max(a - reach, -1.0);
        const double hi = std::min(a + reach, 1.0);
        return Interval{.lo = std::min(s.radii.lo * lo, s.radii.hi * lo),
                        .hi = std::max(s.radii.lo * hi, s.radii.hi * hi)};
    };
    const Interval x = span(s.axis.x);
    const Interval y = span(s.axis.y);
    const Interval z = span(s.axis.z);
    return Box{.min = {.x = x.lo, .y = y.lo, .z = z.lo}, .max = {.x = x.hi, .y = y.hi, .z = z.hi}};
}

Sector checked(const Sector& s) {
    const double out = dmath::length(s.axis);
    WS_ASSERT(std::isfinite(out), "a sector needs a direction");
    WS_ASSERT(out > 0.0, "a sector needs a direction");
    WS_ASSERT(s.cone >= 0.0, "a sector's cone is at least zero");
    WS_ASSERT(s.radii.lo >= 0.0, "a sector's radii are at least zero");
    WS_ASSERT(s.radii.lo <= s.radii.hi, "a sector's radii are ordered");
    return Sector{
        .axis = s.axis * (1.0 / out), .cone = std::min(s.cone, std::numbers::pi), .radii = s.radii};
}

Interval band_weights(const Uplift& o, const Interval& r) noexcept {
    const double below = std::abs(r.lo - o.reference_radius);
    const double above = std::abs(r.hi - o.reference_radius);
    const double nearest =
        r.lo <= o.reference_radius && o.reference_radius <= r.hi ? 0.0 : std::min(below, above);
    return {.lo = band_weight_at(o, std::max(below, above)), .hi = band_weight_at(o, nearest)};
}

// Whether the paint's band holds any of these radii.
bool in_band(const SurfacePaint& o, const Interval& r) noexcept {
    return r.hi >= o.reference_radius - o.band && r.lo <= o.reference_radius + o.band;
}

// Whether the operation can act anywhere at these radii, judged by its radial band alone.
bool reaches(const Operation& op, const Interval& radii) noexcept {
    if (const auto* u = std::get_if<Uplift>(&op)) {
        return band_weights(*u, radii).hi > 0.0;
    }
    if (const auto* p = std::get_if<SurfacePaint>(&op)) {
        return in_band(*p, radii);
    }
    if (const auto* h = std::get_if<Hollow>(&op)) {
        return radii.hi >= h->reference_radius - h->band &&
               radii.lo <= h->reference_radius + h->band;
    }
    return true;
}

// Whether the operation moves the ground straight up or down along each direction from the
// centre. It moves everything made before it with the ground, so the operations before it are read
// where the ground it moved stood.
bool moves_ground(const Operation& op) noexcept {
    if (const auto* d = std::get_if<Displace>(&op)) {
        return d->anchor == Anchor::Surface;
    }
    return std::holds_alternative<Uplift>(op) || std::holds_alternative<Erode>(op) ||
           std::holds_alternative<Hollow>(op);
}

Interval ramp_scales(std::span<const RampStop> ramp) noexcept {
    if (ramp.empty()) {
        return {.lo = 1.0, .hi = 1.0};
    }
    Interval out{.lo = ramp.front().scale, .hi = ramp.front().scale};
    for (const RampStop& stop : ramp) {
        out = {.lo = std::min(out.lo, stop.scale), .hi = std::max(out.hi, stop.scale)};
    }
    return out;
}

Interval product(const Interval& a, const Interval& b) noexcept {
    const std::array corners{a.lo * b.lo, a.lo * b.hi, a.hi * b.lo, a.hi * b.hi};
    return {.lo = std::ranges::min(corners), .hi = std::ranges::max(corners)};
}

// Where ground displaced by `h` scaled by the ramp at its own height stood before, to stand at
// `at` after: valid ramps change slowly enough against the amplitude that ground keeps its order,
// so there is exactly one such place.
double unramped(std::span<const RampStop> ramp, double reference, double h, double at) noexcept {
    if (ramp.empty()) {
        return at - h;
    }
    const auto raised = [&](const RampStop& stop) {
        return reference + stop.height + (h * stop.scale);
    };
    if (!(at > raised(ramp.front()))) {
        return at - (h * ramp.front().scale);
    }
    for (auto hi = std::next(ramp.begin()); hi != ramp.end(); ++hi) {
        const RampStop& lo = *std::prev(hi);
        if (at < raised(*hi)) {
            const double slope = (hi->scale - lo.scale) / (hi->height - lo.height);
            return reference + lo.height + ((at - raised(lo)) / (1.0 + (h * slope)));
        }
    }
    return at - (h * ramp.back().scale);
}

// The radii operations before one raising the ground by `lift` act at, for points it acts on at
// `radii`; when folds may end before it, anywhere it may not have moved them either.
Interval beneath(const Interval& radii, Interval lift, bool any_end) noexcept {
    if (any_end) {
        lift = {.lo = std::min(lift.lo, 0.0), .hi = std::max(lift.hi, 0.0)};
    }
    const double lo = std::max(0.0, radii.lo - lift.hi);
    return {.lo = lo, .hi = std::max(lo, radii.hi - lift.lo)};
}

// A loop an operation acts across, and how far from it, as a share of each vertex's width, the
// operation still varies: uplifts ease across half the width either side, paints fray out to the
// whole width beyond.
struct LoopView {
    const SurfaceLoop* loop = nullptr;
    double reference_radius = 1.0;
    double zone = 1.0;
    // How far, in radians, a warp may move a point before the loop is measured from it.
    double warp = 0.0;
};

std::optional<LoopView> loop_view(const Operation& op) noexcept {
    if (const auto* u = std::get_if<Uplift>(&op)) {
        return LoopView{.loop = u->loop.get(),
                        .reference_radius = u->reference_radius,
                        .zone = 0.5,
                        .warp = u->warp.amplitude / u->reference_radius};
    }
    if (const auto* p = std::get_if<SurfacePaint>(&op); p != nullptr && p->loop != nullptr) {
        return LoopView{
            .loop = p->loop.get(), .reference_radius = p->reference_radius, .zone = 1.0};
    }
    return std::nullopt;
}

enum class Prepared : std::uint8_t { Outside, Inside, Easing };

struct Preparation {
    Prepared kind = Prepared::Easing;
    std::vector<std::uint32_t> edges;
};

// How an operation acts across its loop over the region, looking only at `among` when given:
// edges which include, for every point of the region, the one nearest it.
Preparation prepare(const LoopView& o, const Sector& region,
                    std::optional<std::span<const std::uint32_t>> among) {
    const SurfaceLoop& loop = *o.loop;
    const auto each_edge = [&](auto&& visit) {
        if (among) {
            for (const std::uint32_t e : *among) {
                visit(e);
            }
        } else {
            for (std::size_t e = 0; e < loop.edge_count(); ++e) {
                visit(static_cast<std::uint32_t>(e));
            }
        }
    };
    // Every point of the region, once warped, lies within the cone widened by the warp.
    const double cone = std::min(region.cone + cone_margin + o.warp, std::numbers::pi);
    Preparation out;
    if (cone >= std::numbers::pi) {
        each_edge([&](std::uint32_t e) { out.edges.push_back(e); });
        return out;
    }
    const Vec3& axis = region.axis;
    // A region beyond the cap holding the loop and what it encloses, by more than the loop eases
    // out past its edges, lies wholly outside it.
    if (loop.cap_angle() < std::numbers::pi) {
        const double easing_out = o.zone * loop.max_width() / o.reference_radius;
        if (angle_between(axis, loop.cap_centre()) - loop.cap_angle() - cone >
            (easing_out * (1.0 + 1e-9)) + 1e-12) {
            out.kind = Prepared::Outside;
            return out;
        }
    }
    const SurfaceLoop::Nearest from_axis = among ? loop.nearest(axis, *among) : loop.nearest(axis);
    // No point in the cone is farther than gap + cone from the loop, so its nearest edge lies
    // within gap + 2 cone of the axis.
    const double reach = std::abs(from_axis.signed_angle) + (2.0 * cone) + 1e-9;
    const auto vertices = loop.vertices();
    bool easing = false;
    each_edge([&](std::uint32_t e) {
        const double angle = loop.edge_angle(e, axis);
        if (angle > reach) {
            return;
        }
        out.edges.push_back(e);
        // Points of the cone come no closer to this edge than angle - cone.
        const double width = std::max(vertices[e].width, vertices[(e + 1) % vertices.size()].width);
        const double zone = o.zone * width / o.reference_radius;
        easing = easing || angle - cone <= (zone * (1.0 + 1e-9)) + 1e-12;
    });
    if (!easing) {
        out.kind = from_axis.signed_angle < 0.0 ? Prepared::Inside : Prepared::Outside;
        out.edges.clear();
    }
    return out;
}

// A course an operation acts along, out to each vertex's width.
struct CourseView {
    const SurfacePath* path = nullptr;
    double reference_radius = 1.0;
};

std::optional<CourseView> course_of(const Operation& op) noexcept {
    if (const auto* v = std::get_if<Valley>(&op)) {
        return CourseView{.path = v->course.get(), .reference_radius = v->reference_radius};
    }
    if (const auto* h = std::get_if<Hollow>(&op)) {
        return CourseView{.path = h->course.get(), .reference_radius = h->reference_radius};
    }
    if (const auto* p = std::get_if<SurfacePaint>(&op); p != nullptr && p->course != nullptr) {
        return CourseView{.path = p->course.get(), .reference_radius = p->reference_radius};
    }
    return std::nullopt;
}

// The edges of a course whose width can reach some point of the region, among `among` when given:
// none when an operation along it leaves the region alone.
std::vector<std::uint32_t> prepare_course(const CourseView& o, const Sector& region,
                                          std::optional<std::span<const std::uint32_t>> among) {
    const SurfacePath& course = *o.path;
    std::vector<std::uint32_t> edges;
    const double cone = std::min(region.cone + cone_margin, std::numbers::pi);
    const Vec3& axis = region.axis;
    const auto visit = [&](std::uint32_t e) {
        if (cone < std::numbers::pi) {
            const auto vertices = course.vertices();
            const double width = std::max(vertices[e].width, vertices[e + 1].width);
            // Points of the cone come no closer to this edge than angle - cone.
            const double angle = course.edge_point(e, axis).angle;
            if (angle - cone > ((width / o.reference_radius) * (1.0 + 1e-9)) + 1e-12) {
                return;
            }
        }
        edges.push_back(e);
    };
    if (among) {
        for (const std::uint32_t e : *among) {
            visit(e);
        }
    } else {
        for (std::size_t e = 0; e < course.edge_count(); ++e) {
            visit(static_cast<std::uint32_t>(e));
        }
    }
    return edges;
}

// What the operation needs from the region, or nothing where it leaves the region alone; worked
// out from what it needed over a region holding this one, when given.
std::optional<Evaluator::LoopRegion> loop_region(const Operation& op, const Sector& region,
                                                 const Evaluator::LoopRegion* from) {
    const auto among =
        from != nullptr ? std::optional{std::span<const std::uint32_t>{from->edges}} : std::nullopt;
    if (const auto course = course_of(op)) {
        auto edges = prepare_course(*course, region, among);
        if (edges.empty()) {
            return std::nullopt;
        }
        return Evaluator::LoopRegion{.settled = false, .edges = std::move(edges)};
    }
    const auto view = loop_view(op);
    if (from != nullptr && (!view || from->settled)) {
        return *from;
    }
    if (!view) {
        return Evaluator::LoopRegion{.settled = true, .edges = {}};
    }
    Preparation p = prepare(*view, region, among);
    if (p.kind == Prepared::Outside) {
        return std::nullopt;
    }
    return Evaluator::LoopRegion{.settled = p.kind == Prepared::Inside,
                                 .edges = std::move(p.edges)};
}

// How far an operation moving the ground can raise it, a negative raise lowering it, at points it
// acts on at `radii`; nothing for other operations.
std::optional<Interval> lift_range(const Operation& op, const Evaluator::LoopRegion& loop,
                                   const Interval& radii) {
    if (!moves_ground(op)) {
        return std::nullopt;
    }
    return std::visit(
        Overloaded{
            [&](const Uplift& o) {
                // The ease is 1 where settled inside and anywhere from 0 to 1 elsewhere.
                const Interval w = band_weights(o, radii);
                const double x = o.height * (loop.settled ? 1.0 : 0.0) * w.lo;
                const double y = o.height * w.hi;
                return Interval{.lo = std::min(x, y), .hi = std::max(x, y)};
            },
            [&](const Displace& o) { return product(height_range(o), ramp_scales(o.ramp)); },
            [&](const Erode& o) {
                const double most = o.amplitude * ramp_scales(o.ramp).hi;
                return Interval{.lo = -most, .hi = most};
            },
            [&](const Hollow& o) {
                double deepest = 0.0;
                for (const std::uint32_t e : loop.edges) {
                    deepest =
                        std::max({deepest, (*o.sections)[e].depth, (*o.sections)[e + 1].depth});
                }
                return Interval{.lo = -deepest, .hi = 0.0};
            },
            [](const auto&) { return Interval{}; },
        },
        op);
}

// Where the valley's arc `e` lies across `direction`: the radius of its surface there and how far
// inside its width the direction is. Nothing when its width does not hold the direction.
struct ValleyAcross {
    double surface = 0.0;
    double inside = 0.0;
};

std::optional<ValleyAcross> valley_across(const Valley& o, std::uint32_t e, const Vec3& direction) {
    const SurfacePath::EdgePoint at = o.course->edge_point(e, direction);
    const double across = at.angle * o.reference_radius;
    const double width = o.course->width_at(e, at.along);
    if (!(across < width)) {
        return std::nullopt;
    }
    const ValleySection& a = (*o.sections)[e];
    const ValleySection& b = (*o.sections)[e + 1];
    const auto lerp = [&](double from, double to) { return from + (at.along * (to - from)); };
    const double floor = lerp(a.floor, b.floor);
    const double wall = std::clamp((across - floor) / (width - floor), 0.0, 1.0);
    return ValleyAcross{.surface = lerp(a.bed_radius, b.bed_radius) +
                                   (lerp(a.rise, b.rise) * incline(wall)),
                        .inside = width - across};
}

// How far into the valley's cut p lies, positive inside it, from the arcs among `edges` whose
// width holds p: the most any of them gives. Nothing when none holds it. `r` is the length of p.
std::optional<double> valley_cut(const Valley& o, std::span<const std::uint32_t> edges,
                                 const Vec3& p, double r) {
    const Vec3 direction = dmath::normalized(p);
    std::optional<double> cut;
    for (const std::uint32_t e : edges) {
        if (const auto v = valley_across(o, e, direction)) {
            const double inside = std::min({r - v->surface, v->inside, o.top_radius - r});
            cut = cut ? std::max(*cut, inside) : inside;
        }
    }
    return cut;
}

// The lowest surface of the valley's arcs among `edges` whose width holds the direction.
std::optional<double> valley_surface(const Valley& o, std::span<const std::uint32_t> edges,
                                     const Vec3& direction) {
    std::optional<double> lowest;
    for (const std::uint32_t e : edges) {
        if (const auto v = valley_across(o, e, direction)) {
            lowest = lowest ? std::min(*lowest, v->surface) : v->surface;
        }
    }
    return lowest;
}

// How far the hollow sinks the surface along `direction` within its band, from the arcs among
// `edges` whose width holds it: the most any of them gives.
double hollow_sink(const Hollow& o, std::span<const std::uint32_t> edges, const Vec3& direction) {
    const SurfacePath& course = *o.course;
    const std::vector<HollowSection>& sections = *o.sections;
    double deepest = 0.0;
    for (const std::uint32_t e : edges) {
        const SurfacePath::EdgePoint at = course.edge_point(e, direction);
        const double across = at.angle * o.reference_radius;
        const double width = course.width_at(e, at.along);
        if (!(across < width)) {
            continue;
        }
        const HollowSection& a = sections[e];
        const HollowSection& b = sections[e + 1];
        const auto lerp = [&](double from, double to) { return from + (at.along * (to - from)); };
        const double floor = lerp(a.floor, b.floor);
        const double wall = std::clamp((across - floor) / (width - floor), 0.0, 1.0);
        deepest = std::max(deepest, lerp(a.depth, b.depth) * (1.0 - incline(wall)));
    }
    return deepest;
}

// The last warp worked out at a point, as operations sharing one ask for it again and again.
struct WarpCache {
    const Warp* warp = nullptr;
    double reference_radius = 0.0;
    Vec3 direction;

    const Vec3& at(const Warp& w, const Vec3& d, double radius, double spacing) {
        if (warp == nullptr || !(*warp == w) || reference_radius != radius) {
            warp = &w;
            reference_radius = radius;
            direction = warped(w, d, radius, spacing);
        }
        return direction;
    }
};

// How far across its easing the uplift raises the ground along `direction`, from 0 to 1.
double uplift_ease(const Uplift& o, const Evaluator::LoopRegion& region, const Vec3& direction,
                   double spacing, WarpCache& warps) {
    if (region.settled) {
        return 1.0;
    }
    const SurfaceLoop::Nearest n =
        o.loop->nearest(warps.at(o.warp, direction, o.reference_radius, spacing), region.edges);
    const double t = std::clamp(0.5 - ((n.signed_angle * o.reference_radius) / n.width), 0.0, 1.0);
    return incline(t);
}

// How closely ground() finds where the ground stands.
constexpr double ground_tolerance = 1.0e-6;

// The radius r within `bracket` where r - lift(r) = h: where ground at h stands once raised by a
// lift read at its new height. The lift lies within the bracket's distances from h and changes
// more slowly than the radius, so there is exactly one; it is found by secant steps, halving the
// bracket instead wherever a step would leave it.
template <typename Lift>
double raised_to(double h, Interval bracket, const Lift& lift) {
    constexpr int most_steps = 64;
    const auto miss = [&](double r) { return r - lift(r) - h; };
    double lo = bracket.lo;
    double hi = bracket.hi;
    // Start from h, where the miss is minus the lift, and the fixed point it gives.
    double a = h;
    double fa = -lift(h);
    double b = std::clamp(h - fa, lo, hi);
    for (int step = 0; step < most_steps; ++step) {
        const double fb = miss(b);
        if (std::abs(fb) <= ground_tolerance) {
            return b;
        }
        (fb < 0.0 ? lo : hi) = b;
        if (hi - lo <= ground_tolerance) {
            return 0.5 * (lo + hi);
        }
        double next = fb != fa ? b - (fb * (b - a) / (fb - fa)) : 0.5 * (lo + hi);
        if (!std::isfinite(next) || next <= lo || next >= hi) {
            next = 0.5 * (lo + hi);
        }
        a = b;
        fa = fb;
        b = next;
    }
    return b;
}

// How far past its loop the paint reaches at p, as a share of the width there: fractal noise
// from 0 to 1, keeping only octaves the spacing can show.
double fringe(const SurfacePaint& o, const Vec3& direction, double spacing) noexcept {
    const Vec3 q = direction * o.reference_radius;
    const noise::Fractal fractal{
        .octaves = o.octaves, .frequency = 1.0 / o.wavelength, .lacunarity = 2.0, .gain = 0.5};
    const double cutoff = spacing > 0.0 ? 0.5 / spacing : noise::no_cutoff;
    const double n =
        noise::fbm(o.seed, fractal, q.x, q.y, q.z, cutoff) / noise::amplitude_bound(fractal);
    return std::clamp(0.5 + (0.5 * n), 0.0, 1.0);
}

// Deepest the paint reaches below the surface at this spacing: past the diagonal of a sample cell,
// so every solid corner of a cell the surface crosses shows the coat.
constexpr double coarse_coat_spacings = 1.75;

double paint_floor(const SurfacePaint& o, double spacing) noexcept {
    return -std::max(o.depth, coarse_coat_spacings * spacing);
}

// What the paint leaves of a region's material, given the field so far: its own where it covers
// all of the region, unchanged where it reaches none of it, and no single material otherwise.
void paint_bound(const SurfacePaint& o, bool settled, const Interval& r, const Interval& field,
                 double spacing, std::optional<terrain::MaterialId>& material) {
    const double floor = paint_floor(o, spacing);
    if (field.hi < floor) {
        return;
    }
    const bool in_band_whole =
        r.lo >= o.reference_radius - o.band && r.hi <= o.reference_radius + o.band;
    if (settled && in_band_whole && field.lo >= floor) {
        material = o.material;
    } else {
        material.reset();
    }
}

bool paints(const SurfacePaint& o, const Evaluator::LoopRegion& region, const Vec3& p, double r,
            double field, double spacing) {
    if (std::abs(r - o.reference_radius) > o.band || field < paint_floor(o, spacing)) {
        return false;
    }
    if (region.settled) {
        return true;
    }
    const Vec3 direction = dmath::normalized(p);
    if (o.course != nullptr) {
        // Along any arc whose fraying reaches it.
        const double reach = fringe(o, direction, spacing);
        return std::ranges::any_of(region.edges, [&](std::uint32_t e) {
            const SurfacePath::EdgePoint at = o.course->edge_point(e, direction);
            return at.angle * o.reference_radius < o.course->width_at(e, at.along) * reach;
        });
    }
    const SurfaceLoop::Nearest n = o.loop->nearest(direction, region.edges);
    const double beyond = n.signed_angle * o.reference_radius;
    return beyond <= 0.0 || beyond < n.width * fringe(o, direction, spacing);
}

// Applies an operation that moves no ground to the field at q, `at` from the centre.
void apply(const Operation& op, const Evaluator::LoopRegion& loop, const Vec3& q, double at,
           double spacing, FieldSample& s) {
    std::visit(Overloaded{
                   [&](const ShapeOp& o) {
                       const double d = distance(o.shape, q);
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
                   [&](const Displace& o) {
                       if (o.anchor == Anchor::Surface) {
                           return;
                       }
                       const double scale =
                           ramp_scale(o.ramp, at - s.distance - o.reference_radius);
                       if (scale > 0.0) {
                           s.distance -= scale * height(o, q, spacing);
                       }
                   },
                   [&](const Paint& o) {
                       if (distance(o.shape, q) <= 0.0) {
                           s.material = o.material;
                       }
                   },
                   [&](const SurfacePaint& o) {
                       if (paints(o, loop, q, at, s.distance, spacing)) {
                           s.material = o.material;
                       }
                   },
                   [&](const Valley& o) {
                       if (const auto cut = valley_cut(o, loop.edges, q, at)) {
                           s.distance = std::max(s.distance, *cut);
                       }
                   },
                   [](const Uplift&) {},
                   [](const Hollow&) {},
                   [](const Erode&) {},
               },
               op);
}

// The values a shape's distance takes at the points of a region's directions at `radii`.
Interval distances(const Shape& shape, const Box& box, const Sector& sector,
                   const Interval& radii) {
    if (const auto* sphere = std::get_if<Sphere>(&shape);
        sphere != nullptr && sphere->centre == Vec3{}) {
        return Interval{.lo = radii.lo - sphere->radius, .hi = radii.hi - sphere->radius};
    }
    return distance_range(
        shape, radii == sector.radii
                   ? box
                   : box_of(Sector{.axis = sector.axis, .cone = sector.cone, .radii = radii}));
}

} // namespace

FieldSample evaluate(std::span<const Operation> ops, const Vec3& p, double spacing) {
    return Evaluator(ops, Box{.min = p, .max = p}, spacing)(p);
}

// Heights of the ground before an erosion at the points of its lattice, kept for every sample
// that reads them. A height depends on its point alone, so dropping them all once too many are
// kept changes nothing but time.
struct Evaluator::GroundLattice {
    struct Key {
        std::uint32_t op = 0;
        double step = 0.0;
        std::int64_t i = 0;
        std::int64_t j = 0;
        std::int64_t k = 0;
        friend bool operator==(const Key&, const Key&) = default;
    };
    struct Hash {
        std::size_t operator()(const Key& key) const noexcept {
            return static_cast<std::size_t>(
                dmath::hash(key.op, std::bit_cast<std::uint64_t>(key.step), key.i, key.j, key.k));
        }
    };
    static constexpr std::size_t most_kept = std::size_t{1} << 18;

    std::mutex mutex;
    std::unordered_map<Key, double, Hash> heights;
};

Evaluator::Evaluator(std::span<const Operation> ops, const Box& region, double spacing)
    : Evaluator(std::make_shared<const std::vector<Operation>>(ops.begin(), ops.end()), region,
                sector_of(region), spacing) {
    prepare_all();
}

Evaluator::Evaluator(std::span<const Operation> ops, const Sector& region, double spacing)
    : Evaluator(std::make_shared<const std::vector<Operation>>(ops.begin(), ops.end()),
                box_of(checked(region)), checked(region), spacing) {
    prepare_all();
}

Evaluator::Evaluator(std::shared_ptr<const std::vector<Operation>> ops, const Box& box,
                     const Sector& sector, double spacing)
    : ops_(std::move(ops)), box_(box), sector_(sector), spacing_(spacing) {}

std::vector<Evaluator::Active> Evaluator::prepared(const Sector& region, std::size_t end,
                                                   bool any_end) const {
    std::vector<Active> out;
    out.reserve(end);
    // From the last operation back, as each moves the ground the ones before it act at.
    Interval radii = region.radii;
    for (std::size_t i = end; i-- > 0;) {
        const Operation& op = (*ops_)[i];
        if (!reaches(op, radii)) {
            continue;
        }
        auto loop = loop_region(op, region, nullptr);
        if (!loop) {
            continue;
        }
        Active a{.op = static_cast<std::uint32_t>(i), .loop = std::move(*loop), .radii = radii};
        if (const auto lift = lift_range(op, a.loop, radii)) {
            radii = beneath(radii, *lift, any_end);
        }
        out.push_back(std::move(a));
    }
    std::ranges::reverse(out);
    return out;
}

Sector Evaluator::lattice_region(const Sector& region) const {
    // An erosion reads the ground before it along the directions of its lattice about its
    // reference sphere, wherever that ground stands: over every radius, and over directions turned
    // from the region's as far as its lattice, and those of the erosions it reads in turn, reach.
    double nearest = std::numeric_limits<double>::infinity();
    for (const Operation& op : *ops_) {
        if (const auto* e = std::get_if<Erode>(&op)) {
            nearest = std::min(nearest, e->reference_radius);
        }
    }
    // Seen from the centre, a point that far across the sphere turns by under twice the distance
    // over the radius while that is under a half.
    const double cone =
        lookaround_ < nearest / 2.0
            ? std::min(std::numbers::pi, region.cone + (2.0 * lookaround_ / nearest))
            : std::numbers::pi;
    return Sector{.axis = region.axis,
                  .cone = cone,
                  .radii = {.lo = 0.0, .hi = std::numeric_limits<double>::infinity()}};
}

void Evaluator::prepare_all() {
    active_ = prepared(sector_, ops_->size(), false);
    const std::vector<double> reads = lookarounds(*ops_, spacing_);
    std::size_t end = 0;
    for (const Active& a : active_) {
        if (reads[a.op] > 0.0) {
            lookaround_ += reads[a.op];
            end = a.op;
        }
    }
    if (lookaround_ > 0.0) {
        around_ = lattice_region(sector_);
        around_active_ = prepared(around_, end, true);
        lattice_ = std::make_shared<GroundLattice>();
    }
}

Evaluator Evaluator::within(const Box& part) const {
    return refined(part, sector_of(part));
}

Evaluator Evaluator::within(const Sector& part) const {
    const Sector s = checked(part);
    return refined(box_of(s), s);
}

std::vector<Evaluator::Active> Evaluator::refine(std::span<const Active> active, const Sector& from,
                                                 const Sector& to, bool any_end) const {
    std::vector<Active> out;
    out.reserve(active.size());
    // Over the same directions, only the radii have narrowed.
    const bool same_directions = to.axis == from.axis && to.cone == from.cone;
    Interval radii = to.radii;
    for (const Active& a : std::views::reverse(active)) {
        const Operation& op = (*ops_)[a.op];
        if (!reaches(op, radii)) {
            continue;
        }
        Active narrowed{.op = a.op, .loop = {}, .radii = radii};
        if (same_directions) {
            narrowed.loop = a.loop;
        } else {
            auto loop = loop_region(op, to, &a.loop);
            if (!loop) {
                continue;
            }
            narrowed.loop = std::move(*loop);
        }
        if (const auto lift = lift_range(op, narrowed.loop, radii)) {
            radii = beneath(radii, *lift, any_end);
        }
        out.push_back(std::move(narrowed));
    }
    std::ranges::reverse(out);
    return out;
}

Evaluator Evaluator::refined(const Box& box, const Sector& sector) const {
    Evaluator out{ops_, box, sector, spacing_};
    out.active_ = refine(active_, sector_, sector, false);
    if (lookaround_ > 0.0) {
        out.lookaround_ = lookaround_;
        out.around_ = out.lattice_region(sector);
        out.around_active_ = refine(around_active_, around_, out.around_, true);
        out.lattice_ = lattice_;
    }
    return out;
}

// What each active operation does along one direction that depends on the direction alone, kept
// so the ground and the field beneath it read the costly noise once. Kept for none when empty.
// Computing a term may read an erosion's lattice, which reads the ground before it in turn.
// NOLINTBEGIN(misc-no-recursion)
struct Evaluator::DirectionTerms {
    std::vector<double> values;

    template <typename Compute>
    double get(std::size_t n, const Compute& compute) {
        if (n >= values.size()) {
            return compute();
        }
        double& v = values[n];
        if (std::isnan(v)) {
            v = compute();
        }
        return v;
    }
};
// NOLINTEND(misc-no-recursion)

FieldSample Evaluator::operator()(const Vec3& p) const {
    DirectionTerms none;
    return fold(active_, static_cast<std::uint32_t>(ops_->size()), p, spacing_, none);
}

std::optional<Evaluator::GroundSample> Evaluator::surface(const Vec3& direction,
                                                          double depth) const {
    if (!height_field()) {
        return std::nullopt;
    }
    const auto end = static_cast<std::uint32_t>(ops_->size());
    const Vec3 d = dmath::normalized(direction);
    DirectionTerms terms{
        .values = std::vector<double>(active_.size(), std::numeric_limits<double>::quiet_NaN())};
    const auto h = ground_along(active_, end, d, spacing_, terms);
    if (!h || *h < sector_.radii.lo || *h > sector_.radii.hi) {
        return std::nullopt;
    }
    return GroundSample{.radius = *h,
                        .beneath = fold(active_, end, d * (*h - depth), spacing_, terms)};
}

// Erosion reads the field earlier operations made, and an earlier erosion among them reads the
// field made before it in turn: each call stops at an earlier operation, so it ends.
// NOLINTBEGIN(misc-no-recursion)
std::vector<double> Evaluator::acting_radii(std::span<const Active> active, const Vec3& p,
                                            double spacing, DirectionTerms& terms) const {
    const double r = dmath::length(p);
    std::vector<double> radii(active.size(), r);
    if (!(r > 0.0)) {
        return radii;
    }
    const Vec3 up = p * (1.0 / r);
    WarpCache warps;
    // From the last back: each moving the ground moved everything before it with it, so those
    // are read where the ground it moved stood.
    double at = r;
    for (std::size_t n = active.size(); n-- > 0;) {
        const Active& a = active[n];
        radii[n] = at;
        const double from = std::visit(
            Overloaded{
                [&](const Uplift& o) {
                    const double weight = band_weight(o, at);
                    if (weight == 0.0) {
                        return at;
                    }
                    const double ease = terms.get(n, [&] {
                        return uplift_ease(o, a.loop, dmath::normalized(p), spacing, warps);
                    });
                    return at - (o.height * ease * weight);
                },
                [&](const Displace& o) {
                    return o.anchor == Anchor::Surface
                               ? unramped(o.ramp, o.reference_radius,
                                          terms.get(n, [&] { return height(o, p, spacing); }), at)
                               : at;
                },
                [&](const Erode& o) {
                    return at - terms.get(n, [&] { return erosion(o, a.op, up, spacing); });
                },
                [&](const Hollow& o) {
                    if (!(std::abs(at - o.reference_radius) <= o.band)) {
                        return at;
                    }
                    return at + terms.get(n, [&] {
                        return hollow_sink(o, a.loop.edges, dmath::normalized(p));
                    });
                },
                [&](const auto&) { return at; },
            },
            (*ops_)[a.op]);
        at = std::max(from, 0.0);
    }
    return radii;
}

FieldSample Evaluator::fold(std::span<const Active> active, std::uint32_t end, const Vec3& p,
                            double spacing, DirectionTerms& terms) const {
    std::size_t count = 0;
    while (count < active.size() && active[count].op < end) {
        ++count;
    }
    const std::span<const Active> acting = active.first(count);
    const std::vector<double> radii = acting_radii(acting, p, spacing, terms);
    const double r = dmath::length(p);
    FieldSample s;
    for (std::size_t n = 0; n < count; ++n) {
        const double at = radii[n];
        apply((*ops_)[acting[n].op], acting[n].loop, at == r ? p : p * (at / r), at, spacing, s);
    }
    return s;
}

double Evaluator::ground_height(const Erode& o, std::uint32_t op, const Vec3& q,
                                double step) const {
    const double r = dmath::length(q);
    if (!(r > 0.0)) {
        return 0.0;
    }
    // Where no ground has yet been made, there is nothing to wear.
    DirectionTerms none;
    const auto ground = ground_along(around_active_, op, q * (1.0 / r), step, none);
    return ground ? *ground - o.reference_radius : 0.0;
}

double Evaluator::erosion(const Erode& o, std::uint32_t op, const Vec3& up, double spacing) const {
    const double step = erosion_step(o, spacing);
    if (step == 0.0) {
        return 0.0;
    }
    // The height of the ground before this operation along each direction, read on a lattice
    // about the reference sphere and smoothed between its points by a quadratic B-spline, whose
    // slope is continuous. Read by direction alone, the wear is the same at every radius, so the
    // ground it moves stays one height along each direction and never folds over itself.
    const Vec3 u = up * (o.reference_radius / step);
    const auto on_lattice = [](double v) { return std::abs(v) < 0x1p52; };
    if (!on_lattice(u.x) || !on_lattice(u.y) || !on_lattice(u.z)) {
        return 0.0;
    }
    const std::array<std::int64_t, 3> centre{static_cast<std::int64_t>(std::floor(u.x + 0.5)),
                                             static_cast<std::int64_t>(std::floor(u.y + 0.5)),
                                             static_cast<std::int64_t>(std::floor(u.z + 0.5))};
    const auto key = [&](std::size_t n) {
        return GroundLattice::Key{.op = op,
                                  .step = step,
                                  .i = centre[0] + static_cast<std::int64_t>(n / 9) - 1,
                                  .j = centre[1] + static_cast<std::int64_t>((n / 3) % 3) - 1,
                                  .k = centre[2] + static_cast<std::int64_t>(n % 3) - 1};
    };
    std::array<double, 27> heights{};
    std::array<bool, 27> missing{};
    bool any_missing = false;
    {
        const std::scoped_lock lock{lattice_->mutex};
        for (std::size_t n = 0; n < heights.size(); ++n) {
            const auto found = lattice_->heights.find(key(n));
            if (found != lattice_->heights.end()) {
                heights[n] = found->second;
            } else {
                missing[n] = true;
                any_missing = true;
            }
        }
    }
    // Reading a height may run an earlier erosion, which locks the lattice in turn.
    if (any_missing) {
        for (std::size_t n = 0; n < heights.size(); ++n) {
            if (missing[n]) {
                const GroundLattice::Key k = key(n);
                heights[n] = ground_height(o, op,
                                           Vec3{.x = static_cast<double>(k.i) * step,
                                                .y = static_cast<double>(k.j) * step,
                                                .z = static_cast<double>(k.k) * step},
                                           step);
            }
        }
        const std::scoped_lock lock{lattice_->mutex};
        if (lattice_->heights.size() + heights.size() > GroundLattice::most_kept) {
            lattice_->heights.clear();
        }
        for (std::size_t n = 0; n < heights.size(); ++n) {
            if (missing[n]) {
                lattice_->heights.try_emplace(key(n), heights[n]);
            }
        }
    }
    struct Spline {
        std::array<double, 3> value;
        std::array<double, 3> slope;
    };
    const auto spline = [](double t) {
        const double before = 0.5 - t;
        const double after = 0.5 + t;
        return Spline{.value = {0.5 * before * before, 0.75 - (t * t), 0.5 * after * after},
                      .slope = {-before, -2.0 * t, after}};
    };
    const Spline sx = spline(u.x - static_cast<double>(centre[0]));
    const Spline sy = spline(u.y - static_cast<double>(centre[1]));
    const Spline sz = spline(u.z - static_cast<double>(centre[2]));
    double height = 0.0;
    Vec3 rise{};
    for (std::size_t n = 0; n < heights.size(); ++n) {
        const std::size_t a = n / 9;
        const std::size_t b = (n / 3) % 3;
        const std::size_t c = n % 3;
        const double h = heights[n];
        height += sx.value[a] * sy.value[b] * sz.value[c] * h;
        rise.x += sx.slope[a] * sy.value[b] * sz.value[c] * h;
        rise.y += sx.value[a] * sy.slope[b] * sz.value[c] * h;
        rise.z += sx.value[a] * sy.value[b] * sz.slope[c] * h;
    }
    rise = rise * (1.0 / step);
    const double scale = ramp_scale(o.ramp, height);
    if (scale == 0.0) {
        return 0.0;
    }
    // The lattice lies on the reference sphere: its slopes are rises per metre across it.
    const Vec3 slope = rise - (up * dmath::dot(rise, up));
    const double crest =
        std::clamp((height - o.foot_height) / (o.peak_height - o.foot_height), 0.0, 1.0);
    const noise::Fractal fractal{
        .octaves = o.octaves, .frequency = 1.0 / o.wavelength, .lacunarity = 2.0, .gain = o.gain};
    const double cutoff = spacing > 0.0 ? 0.5 / spacing : noise::no_cutoff;
    const double e = noise::erosion(o.seed, fractal,
                                    {.point = up * o.reference_radius,
                                     .up = up,
                                     .slope = slope,
                                     .crest = crest,
                                     .full_slope = o.full_slope},
                                    cutoff);
    return scale * o.amplitude * e / noise::amplitude_bound(fractal);
}
// NOLINTEND(misc-no-recursion)

namespace {

// Whether the operation leaves ground lying at one radius above each direction.
bool keeps_height_field(const Operation& op) noexcept {
    if (const auto* o = std::get_if<ShapeOp>(&op)) {
        // A sphere holding the centre meets every direction from it once.
        const auto* sphere = std::get_if<Sphere>(&o->shape);
        return sphere != nullptr && dmath::length(sphere->centre) < sphere->radius &&
               o->blend == 0.0;
    }
    if (const auto* o = std::get_if<Displace>(&op)) {
        return o->anchor == Anchor::Surface;
    }
    return true;
}

// The outermost solid along unit direction `d` once a sphere holding the centre is combined with
// ground whose outermost solid is `h`.
std::optional<double> combined(const ShapeOp& o, const Vec3& d, std::optional<double> h) {
    const auto& sphere = std::get<Sphere>(o.shape);
    // Where the ray from the centre leaves the sphere.
    const double along = dmath::dot(d, sphere.centre);
    const double r =
        along + std::sqrt((along * along) + ((sphere.radius * sphere.radius) -
                                             dmath::dot(sphere.centre, sphere.centre)));
    switch (o.combine) {
    case Combine::Add:
        return h ? std::max(*h, r) : r;
    case Combine::Subtract:
        // Ground above the sphere stands over a hollow; nothing stands where none does.
        return h && *h > r ? h : std::nullopt;
    case Combine::Intersect:
        return h ? std::optional{std::min(*h, r)} : std::nullopt;
    }
    return h;
}

// Where ground at `before` stands once a hollow sinks it by `sink` within its band: beyond the
// band it stands where it was, and below the band its foot is the last radius still solid.
double hollowed(const Hollow& o, double sink, double before) noexcept {
    if (sink == 0.0) {
        return before;
    }
    const double foot = o.reference_radius - o.band;
    const double top = o.reference_radius + o.band;
    double outer = before > top ? before : std::min(before, foot);
    if (before - sink >= foot) {
        outer = std::max(outer, std::min(before - sink, top));
    }
    return outer;
}

} // namespace

bool Evaluator::height_field() const {
    return std::ranges::all_of(active_, [&](const Active& a) {
        const Operation& op = (*ops_)[a.op];
        if (keeps_height_field(op)) {
            return true;
        }
        // Anything else may act here only where it turns no solid open nor open solid.
        const Box at = box_of(Sector{.axis = sector_.axis, .cone = sector_.cone, .radii = a.radii});
        return !influence(op).intersects(at);
    });
}

std::optional<double> Evaluator::ground(const Vec3& direction) const {
    if (!height_field()) {
        return std::nullopt;
    }
    DirectionTerms none;
    const auto h = ground_along(active_, static_cast<std::uint32_t>(ops_->size()),
                                dmath::normalized(direction), spacing_, none);
    if (!h || *h < sector_.radii.lo || *h > sector_.radii.hi) {
        return std::nullopt;
    }
    return h;
}

// Erosions read the ground before them through this, running earlier erosions in turn.
// NOLINTBEGIN(misc-no-recursion)
std::optional<double> Evaluator::ground_along(std::span<const Active> active, std::uint32_t end,
                                              const Vec3& d, double spacing,
                                              DirectionTerms& terms) const {
    WarpCache warps;
    // The outermost solid so far, from the first operation on; nothing while none is solid.
    std::optional<double> h;
    for (std::size_t n = 0; n < active.size(); ++n) {
        const Active& a = active[n];
        if (a.op >= end) {
            break;
        }
        const Operation& op = (*ops_)[a.op];
        if (!keeps_height_field(op)) {
            continue;
        }
        if (const auto* o = std::get_if<ShapeOp>(&op)) {
            h = combined(*o, d, h);
            continue;
        }
        if (!h) {
            continue;
        }
        const double before = *h;
        std::visit(Overloaded{
                       [&](const Displace& o) {
                           h = before + (terms.get(n, [&] { return height(o, d, spacing); }) *
                                         ramp_scale(o.ramp, before - o.reference_radius));
                       },
                       [&](const Uplift& o) {
                           const double raise = o.height * terms.get(n, [&] {
                               return uplift_ease(o, a.loop, d, spacing, warps);
                           });
                           const double low = before + std::min(raise, 0.0);
                           const double high = before + std::max(raise, 0.0);
                           h = raised_to(before, {.lo = low, .hi = high},
                                         [&](double r) { return raise * band_weight(o, r); });
                       },
                       [&](const Erode& o) {
                           h = before + terms.get(n, [&] { return erosion(o, a.op, d, spacing); });
                       },
                       [&](const Hollow& o) {
                           h = hollowed(
                               o, terms.get(n, [&] { return hollow_sink(o, a.loop.edges, d); }),
                               before);
                       },
                       [&](const Valley& o) {
                           // Ground above the top stands over the valley's cut.
                           if (before <= o.top_radius) {
                               if (const auto surface = valley_surface(o, a.loop.edges, d)) {
                                   h = std::min(before, *surface);
                               }
                           }
                       },
                       [](const auto&) {},
                   },
                   op);
        h = std::max(*h, 0.0);
    }
    return h;
}
// NOLINTEND(misc-no-recursion)

namespace {

// The lowest radius from `floor` up from which the region's bounds show it clear out to its
// outermost, to within `tolerance`, given one known clear. Searched down from that one, near which
// it mostly lies, in steps doubling until one is not clear.
template <typename Clear>
double lowest_clear(double floor, double clear, double tolerance, const Clear& clear_from) {
    if (clear_from(floor)) {
        return floor;
    }
    double solid = floor;
    double step = tolerance;
    while (clear - step > solid) {
        if (!clear_from(clear - step)) {
            solid = clear - step;
            break;
        }
        clear -= step;
        step *= 2.0;
    }
    while (clear - solid > tolerance) {
        const double mid = 0.5 * (solid + clear);
        (clear_from(mid) ? clear : solid) = mid;
    }
    return clear;
}

} // namespace

double Evaluator::clear_above(double tolerance) const {
    return lowest_clear(sector_.radii.lo, sector_.radii.hi, tolerance, [&](double r) {
        const Sector above{
            .axis = sector_.axis, .cone = sector_.cone, .radii = {.lo = r, .hi = sector_.radii.hi}};
        return bound_within(acting_within(above.radii), box_of(above), above).distance.lo > 0.0;
    });
}

std::vector<std::optional<Interval>> Evaluator::acting_within(Interval radii) const {
    std::vector<std::optional<Interval>> out(active_.size());
    for (std::size_t i = active_.size(); i-- > 0;) {
        const Active& a = active_[i];
        const Operation& op = (*ops_)[a.op];
        if (!reaches(op, radii)) {
            continue;
        }
        out[i] = radii;
        if (const auto lift = lift_range(op, a.loop, radii)) {
            radii = beneath(radii, *lift, false);
        }
    }
    return out;
}

FieldBound Evaluator::bound() const {
    std::vector<std::optional<Interval>> radii;
    radii.reserve(active_.size());
    for (const Active& a : active_) {
        radii.emplace_back(a.radii);
    }
    return bound_within(radii, box_, sector_);
}

FieldBound Evaluator::bound_within(std::span<const std::optional<Interval>> acting, const Box& box,
                                   const Sector& sector) const {
    const double spacing = spacing_;
    FieldBound b{.distance = {.lo = far_away, .hi = far_away}, .material = terrain::material_none};
    for (std::size_t i = 0; i < active_.size(); ++i) {
        const std::optional<Interval>& acting_radii = acting[i];
        if (!acting_radii) {
            continue;
        }
        const Active& a = active_[i];
        Interval& f = b.distance;
        const Interval& radii = *acting_radii;
        // Where operations after this one moved the ground, the points it is read at lie in the
        // region's directions at these radii.
        const auto shape_distances = [&](const Shape& shape) {
            return distances(shape, box, sector, radii);
        };
        std::visit(
            Overloaded{
                [&](const ShapeOp& o) {
                    const Interval r = shape_distances(o.shape);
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
                    if (o.anchor != Anchor::Surface) {
                        const Interval h = height_range(o);
                        f = Interval{.lo = f.lo - h.hi, .hi = f.hi - h.lo};
                    }
                },
                [&](const Paint& o) {
                    const Interval r = shape_distances(o.shape);
                    if (r.hi <= 0.0) {
                        b.material = o.material;
                    } else if (r.lo <= 0.0) {
                        b.material.reset();
                    }
                },
                [&](const SurfacePaint& o) {
                    paint_bound(o, a.loop.settled, radii, f, spacing, b.material);
                },
                [&](const Valley& o) {
                    // Cut or not, nothing is ever nearer the surface than its distance below the
                    // lowest bed of the edges here, or past the top.
                    double bed = o.top_radius;
                    for (const std::uint32_t e : a.loop.edges) {
                        bed = std::min(
                            {bed, (*o.sections)[e].bed_radius, (*o.sections)[e + 1].bed_radius});
                    }
                    const double most = std::min(radii.hi - bed, o.top_radius - radii.lo);
                    f = Interval{.lo = f.lo, .hi = std::max(f.hi, most)};
                },
                // Moving the ground moves what is read, never the values there.
                [](const Uplift&) {},
                [](const Hollow&) {},
                [](const Erode&) {},
            },
            (*ops_)[a.op]);
    }
    return b;
}

FieldBound bound(std::span<const Operation> ops, const Box& box, double spacing) {
    return Evaluator(ops, box, spacing).bound();
}

double reach_within(const Operation& op, const Box& box) {
    const auto* uplift = std::get_if<Uplift>(&op);
    if (uplift == nullptr) {
        return reach(op);
    }
    const double weight = band_weights(*uplift, radial_range(box)).hi;
    if (weight == 0.0 ||
        prepare(*loop_view(op), sector_of(box), std::nullopt).kind == Prepared::Outside) {
        return 0.0;
    }
    return std::abs(uplift->height) * weight;
}

} // namespace ws::model
