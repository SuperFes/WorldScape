#include <ws/surface/patch.hpp>

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace ws::surface {

using dmath::Vec3;
using LatticeTriangle = geodesic::Lattice::Triangle;
using LatticeVertex = geodesic::Lattice::Vertex;

namespace {

double angle_between(const Vec3& a, const Vec3& b) noexcept {
    return dmath::atan2(dmath::length(dmath::cross(a, b)), dmath::dot(a, b));
}

std::array<Vec3, 8> corners_of(const model::Box& b) {
    std::array<Vec3, 8> out{};
    for (std::size_t k = 0; k < out.size(); ++k) {
        out.at(k) = {.x = (k & 1U) != 0 ? b.max.x : b.min.x,
                     .y = (k & 2U) != 0 ? b.max.y : b.min.y,
                     .z = (k & 4U) != 0 ? b.max.z : b.min.z};
    }
    return out;
}

// Nearest any point of the box comes to the centre.
double nearest_radius(const model::Box& b) noexcept {
    const auto axis = [](double lo, double hi) { return std::max({lo, -hi, 0.0}); };
    return dmath::length(Vec3{
        .x = axis(b.min.x, b.max.x), .y = axis(b.min.y, b.max.y), .z = axis(b.min.z, b.max.z)});
}

} // namespace

namespace {

// The ground's corners, each once, sorted.
std::vector<LatticeVertex> corners_of(const geodesic::Lattice& lattice,
                                      std::span<const LatticeTriangle> triangles) {
    std::vector<LatticeVertex> out;
    out.reserve(triangles.size() * 3);
    for (const LatticeTriangle& t : triangles) {
        const auto c = lattice.corners(t);
        out.insert(out.end(), c.begin(), c.end());
    }
    std::ranges::sort(out);
    const auto [first, last] = std::ranges::unique(out);
    out.erase(first, last);
    return out;
}

Patch empty(bool solid) {
    return Patch{.ground = {},
                 .solid_corners = solid ? mesh::CornerMask{0xFF} : mesh::CornerMask{0}};
}

// Empty or full, for a box the field's bounds show to lie wholly above or below the ground.
std::optional<Patch> clear_of_ground(const model::Evaluator& field, const model::Box& box) {
    const model::FieldBound bound = field.within(box).bound();
    if (bound.distance.lo > 0.0) {
        return empty(false);
    }
    if (bound.distance.hi < 0.0) {
        return empty(true);
    }
    return std::nullopt;
}

// How far out from the centre the ground lies along `d`, where the ray meets one of its facets.
std::optional<double> ground_along(const mesh::TriangleMesh& m, const Vec3& d) noexcept {
    for (const mesh::Triangle& t : m.triangles) {
        const Vec3& a = m.positions[t.corners[0]];
        const Vec3 ab = m.positions[t.corners[1]] - a;
        const Vec3 ac = m.positions[t.corners[2]] - a;
        const Vec3 p = dmath::cross(d, ac);
        const double det = dmath::dot(ab, p);
        if (det == 0.0) {
            continue;
        }
        const Vec3 o = -a;
        const double u = dmath::dot(o, p) / det;
        if (u < 0.0 || u > 1.0) {
            continue;
        }
        const Vec3 q = dmath::cross(o, ab);
        const double v = dmath::dot(d, q) / det;
        if (v < 0.0 || u + v > 1.0) {
            continue;
        }
        const double along = dmath::dot(ac, q) / det;
        if (along > 0.0) {
            return along;
        }
    }
    return std::nullopt;
}

// The box's corners beneath the ground.
Result<mesh::CornerMask> solid_corners(const mesh::TriangleMesh& surface,
                                       const mesh::BoxBounds& box) {
    mesh::CornerMask out = 0;
    for (unsigned k = 0; k < 8; ++k) {
        const Vec3 c = box.corner(k);
        const double r = dmath::length(c);
        const auto ground = ground_along(surface, c / r);
        if (!ground) {
            return make_error(ErrorCode::NotFound, "no ground found over a corner of a box");
        }
        if (r < *ground) {
            out = static_cast<mesh::CornerMask>(out | (1U << k));
        }
    }
    return out;
}

} // namespace

mesh::BoxBounds bounds_of(const model::Box& box) noexcept {
    return {.min = box.min, .max = box.max};
}

Result<Patch> ground_in_box(const model::Evaluator& field, const geodesic::Lattice& lattice,
                            const model::Box& box) {
    const double inner = nearest_radius(box);
    if (!(inner > 0.0)) {
        return make_error(ErrorCode::InvalidArgument,
                          "a box holding the planet's centre has no ground to stand on");
    }
    if (auto clear = clear_of_ground(field, box)) {
        return std::move(*clear);
    }
    const std::array<Vec3, 8> corners = corners_of(box);
    double outer = 0.0;
    Vec3 middle;
    for (const Vec3& c : corners) {
        outer = std::max(outer, dmath::length(c));
        middle = middle + c;
    }
    const Vec3 axis = dmath::normalized(middle);
    // A cone holding the box: the corners are its widest.
    double cone = 0.0;
    for (const Vec3& c : corners) {
        cone = std::max(cone, angle_between(axis, c));
    }

    // Of the triangles in the cone, those whose column between the box's radii reaches it,
    // judged by the corners' box grown by an edge for the arcs bulging between them.
    std::vector<LatticeTriangle> triangles;
    const double bulge = lattice.longest_edge() * outer;
    for (const LatticeTriangle& t : lattice.meeting(axis, cone)) {
        model::Box reach{.min = {.x = HUGE_VAL, .y = HUGE_VAL, .z = HUGE_VAL},
                         .max = {.x = -HUGE_VAL, .y = -HUGE_VAL, .z = -HUGE_VAL}};
        for (const LatticeVertex& v : lattice.corners(t)) {
            const Vec3 d = geodesic::Lattice::direction(v);
            for (const double r : {inner, outer}) {
                const Vec3 p = d * r;
                reach.min = {.x = std::min(reach.min.x, p.x),
                             .y = std::min(reach.min.y, p.y),
                             .z = std::min(reach.min.z, p.z)};
                reach.max = {.x = std::max(reach.max.x, p.x),
                             .y = std::max(reach.max.y, p.y),
                             .z = std::max(reach.max.z, p.z)};
            }
        }
        if (reach.expanded(bulge).intersects(box)) {
            triangles.push_back(t);
        }
    }
    const std::vector<LatticeVertex> vertices = corners_of(lattice, triangles);
    double reach = cone;
    for (const LatticeVertex& v : vertices) {
        reach = std::max(reach, angle_between(axis, geodesic::Lattice::direction(v)));
    }
    const model::Evaluator local =
        field.within(model::Sector{.axis = axis, .cone = reach, .radii = field.region().radii});

    // Each vertex at the ground, of the material just below it.
    mesh::TriangleMesh surface;
    std::vector<mesh::MaterialId> beneath;
    surface.positions.reserve(vertices.size());
    beneath.reserve(vertices.size());
    double lowest = HUGE_VAL;
    double highest = 0.0;
    for (const LatticeVertex& v : vertices) {
        const Vec3 d = geodesic::Lattice::direction(v);
        const auto g = local.surface(d, 0.25 * local.spacing());
        if (!g) {
            return make_error(ErrorCode::NotFound,
                              "no ground found under a box: outside the field's radii, or no "
                              "height field there");
        }
        surface.positions.push_back(d * g->radius);
        beneath.push_back(g->beneath.material);
        lowest = std::min(lowest, g->radius);
        highest = std::max(highest, g->radius);
    }
    // Facets sag below their corners by far less than the lattice's spacing.
    const double spacing = lattice.longest_edge() * highest;
    if (highest + spacing < inner) {
        return empty(false);
    }
    if (lowest - spacing > outer) {
        return empty(true);
    }

    // Each facet takes the material most of its corners stand on, or its first corner's.
    const auto index = [&](const LatticeVertex& v) {
        return static_cast<std::uint32_t>(std::ranges::lower_bound(vertices, v) - vertices.begin());
    };
    surface.triangles.reserve(triangles.size());
    for (const LatticeTriangle& t : triangles) {
        const auto c = lattice.corners(t);
        const std::array<std::uint32_t, 3> at{index(c[0]), index(c[1]), index(c[2])};
        const mesh::MaterialId second = beneath[at[1]];
        surface.triangles.push_back(
            {.corners = at, .material = second == beneath[at[2]] ? second : beneath[at[0]]});
    }

    const mesh::BoxBounds bounds = bounds_of(box);
    auto solid = solid_corners(surface, bounds);
    if (!solid) {
        return std::unexpected{std::move(solid.error())};
    }
    return Patch{.ground = mesh::clip_to_box(surface, bounds), .solid_corners = *solid};
}

} // namespace ws::surface
