#include <ws/surface/patch.hpp>

#include <ws/dmath/math.hpp>
#include <ws/surface/column.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <format>
#include <optional>
#include <vector>

namespace ws::surface {

using dmath::Vec3;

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

// Empty or full, for a box the field's bounds show to lie wholly above or below the ground.
std::optional<Result<mesh::Solid>> clear_of_ground(const model::Evaluator& field,
                                                   const model::Box& box, mesh::MaterialId cap) {
    const model::FieldBound bound = field.within(box).bound();
    if (bound.distance.lo > 0.0) {
        return mesh::Solid{};
    }
    if (bound.distance.hi < 0.0) {
        return mesh::Solid::box(box.min, box.max, cap);
    }
    return std::nullopt;
}

} // namespace

Result<mesh::Solid> ground_in_box(const model::Evaluator& field, const geodesic::Lattice& lattice,
                                  const model::Box& box, mesh::MaterialId cap) {
    const double inner = nearest_radius(box);
    if (!(inner > 0.0)) {
        return make_error(ErrorCode::InvalidArgument,
                          "a box holding the planet's centre has no ground to stand on");
    }
    if (auto clear = clear_of_ground(field, box, cap)) {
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
    std::vector<LatticeTriangle> under;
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
            under.push_back(t);
        }
    }
    const std::vector<LatticeTriangle> triangles = without_pinches(lattice, std::move(under));
    const std::vector<LatticeVertex> vertices = surface::corners_of(lattice, triangles);
    double reach = cone;
    for (const LatticeVertex& v : vertices) {
        reach = std::max(reach, angle_between(axis, geodesic::Lattice::direction(v)));
    }
    const model::Evaluator local =
        field.within(model::Sector{.axis = axis, .cone = reach, .radii = field.region().radii});

    // Each vertex at the ground, of the material just below it.
    std::vector<double> radii;
    std::vector<mesh::MaterialId> beneath;
    radii.reserve(vertices.size());
    beneath.reserve(vertices.size());
    for (const LatticeVertex& v : vertices) {
        const Vec3 d = geodesic::Lattice::direction(v);
        const auto g = local.ground(d);
        if (!g) {
            return make_error(ErrorCode::NotFound,
                              "no ground found under a box: outside the field's radii, or no "
                              "height field there");
        }
        radii.push_back(*g);
        beneath.push_back(local(d * (*g - (0.25 * local.spacing()))).material);
    }
    const auto [lowest, highest] = std::ranges::minmax(radii);
    // Facets sag below their corners by far less than the lattice's spacing.
    const double spacing = lattice.longest_edge() * highest;
    if (highest + spacing < inner) {
        return mesh::Solid{};
    }
    if (lowest - spacing > outer) {
        return mesh::Solid::box(box.min, box.max, cap);
    }

    // Each facet takes the material most of its corners stand on, or its first corner's.
    std::vector<mesh::MaterialId> materials;
    materials.reserve(triangles.size());
    const auto at = [&](const LatticeVertex& v) {
        return beneath[static_cast<std::size_t>(std::ranges::lower_bound(vertices, v) -
                                                vertices.begin())];
    };
    for (const LatticeTriangle& t : triangles) {
        const auto c = lattice.corners(t);
        const mesh::MaterialId second = at(c[1]);
        materials.push_back(second == at(c[2]) ? second : at(c[0]));
    }
    const double floor = std::min(inner, lowest) - spacing;
    if (!(floor > 0.0)) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("ground under a box reaches the planet's centre ({} m)", lowest));
    }
    auto m = column(lattice, triangles, materials, radii, floor, cap);
    if (!m) {
        return std::unexpected{std::move(m.error())};
    }
    auto solid = mesh::Solid::from_mesh(*m);
    if (!solid) {
        return std::unexpected{std::move(solid.error())};
    }
    auto clip = mesh::Solid::box(box.min, box.max, cap);
    if (!clip) {
        return std::unexpected{std::move(clip.error())};
    }
    return solid->intersected(*clip);
}

} // namespace ws::surface
