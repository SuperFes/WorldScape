#include <ws/surface/edit.hpp>

#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>
#include <utility>

namespace ws::surface {

using dmath::Vec3;

namespace {

// Faces of a carving shape, until what lies behind them is known.
constexpr mesh::MaterialId unsettled = std::numeric_limits<mesh::MaterialId>::max();
// Faces filling the box's sides while the ground is a solid.
constexpr mesh::MaterialId closing = unsettled - 1;

// Segments around a circle of `radius` whose chords are at most `edge` long, a multiple of four
// so the poles and equator fall on vertices.
int segments_for(double radius, double edge) {
    constexpr int fewest = 8;
    constexpr int most = 1024;
    const double around = 2.0 * std::numbers::pi * radius / edge;
    return static_cast<int>(std::clamp(std::ceil(around / 4.0) * 4.0, static_cast<double>(fewest),
                                       static_cast<double>(most)));
}

} // namespace

Result<mesh::Solid> shape_solid(const model::Shape& shape, double edge, mesh::MaterialId material) {
    if (!(edge > 0.0) || !std::isfinite(edge)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("shapes cannot be made with edges of {} m", edge));
    }
    if (const auto* s = std::get_if<model::Sphere>(&shape)) {
        return mesh::Solid::sphere(s->centre, s->radius, segments_for(s->radius, edge), material);
    }
    const auto& c = std::get<model::Capsule>(shape);
    return mesh::Solid::capsule(c.a, c.b, c.radius, segments_for(c.radius, edge), material);
}

Result<Patch> apply_shape(const Patch& patch, const model::ShapeOp& op, const model::Box& box,
                          double edge, const MaterialInside& material_inside) {
    if (op.blend != 0.0) {
        return make_error(ErrorCode::Unsupported,
                          std::format("a blend of {} m cannot be made of facets", op.blend));
    }
    const bool adds = op.combine == model::Combine::Add;
    auto shape = shape_solid(op.shape, edge, adds ? op.material : unsettled);
    if (!shape) {
        return std::unexpected{std::move(shape.error())};
    }
    const mesh::BoxBounds bounds = bounds_of(box);
    auto closed = mesh::close_in_box(patch.ground, bounds, patch.solid_corners, closing);
    if (!closed) {
        return std::unexpected{std::move(closed.error())};
    }
    auto ground = closed->triangles.empty() ? Result<mesh::Solid>{mesh::Solid{}}
                                            : mesh::Solid::from_mesh(*closed);
    if (!ground) {
        return std::unexpected{std::move(ground.error())};
    }
    Result<mesh::Solid> out = mesh::Solid{};
    switch (op.combine) {
    case model::Combine::Add: {
        auto clip = mesh::Solid::box(box.min, box.max, closing);
        if (!clip) {
            return std::unexpected{std::move(clip.error())};
        }
        auto inside = shape->intersected(*clip);
        if (!inside) {
            return std::unexpected{std::move(inside.error())};
        }
        out = ground->united(*inside);
        break;
    }
    case model::Combine::Subtract:
        out = ground->subtracted(*shape);
        break;
    case model::Combine::Intersect:
        out = ground->intersected(*shape);
        break;
    }
    if (!out) {
        return std::unexpected{std::move(out.error())};
    }

    // Faces cut into the ground show what it is made of just behind them.
    mesh::TriangleMesh m = out->mesh();
    for (mesh::Triangle& t : m.triangles) {
        if (t.material != unsettled) {
            continue;
        }
        const Vec3& a = m.positions[t.corners[0]];
        const Vec3& b = m.positions[t.corners[1]];
        const Vec3& c = m.positions[t.corners[2]];
        const Vec3 outward = dmath::normalized(dmath::cross(b - a, c - a));
        const Vec3 middle = (a + b + c) * (1.0 / 3.0);
        t.material = material_inside(middle - (outward * (0.01 * edge)));
    }
    auto opened = mesh::open_in_box(m, bounds, closing);
    if (!opened) {
        return std::unexpected{std::move(opened.error())};
    }
    return Patch{.ground = std::move(opened->sheet), .solid_corners = opened->inside};
}

} // namespace ws::surface
