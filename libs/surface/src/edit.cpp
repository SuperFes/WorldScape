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

Result<mesh::Solid> apply_shape(const mesh::Solid& patch, const model::ShapeOp& op,
                                const model::Box& box, double edge, mesh::MaterialId cap,
                                const MaterialInside& material_inside) {
    if (op.blend != 0.0) {
        return make_error(ErrorCode::Unsupported,
                          std::format("a blend of {} m cannot be made of facets", op.blend));
    }
    const bool adds = op.combine == model::Combine::Add;
    auto shape = shape_solid(op.shape, edge, adds ? op.material : unsettled);
    if (!shape) {
        return std::unexpected{std::move(shape.error())};
    }
    Result<mesh::Solid> out = mesh::Solid{};
    switch (op.combine) {
    case model::Combine::Add: {
        auto clip = mesh::Solid::box(box.min, box.max, cap);
        if (!clip) {
            return std::unexpected{std::move(clip.error())};
        }
        auto inside = shape->intersected(*clip);
        if (!inside) {
            return std::unexpected{std::move(inside.error())};
        }
        out = patch.united(*inside);
        break;
    }
    case model::Combine::Subtract:
        out = patch.subtracted(*shape);
        break;
    case model::Combine::Intersect:
        out = patch.intersected(*shape);
        break;
    }
    if (!out || adds) {
        return out;
    }

    // Faces cut into the ground show what it is made of just behind them.
    mesh::TriangleMesh m = out->mesh();
    bool any = false;
    for (mesh::Triangle& t : m.triangles) {
        if (t.material != unsettled) {
            continue;
        }
        any = true;
        const Vec3& a = m.positions[t.corners[0]];
        const Vec3& b = m.positions[t.corners[1]];
        const Vec3& c = m.positions[t.corners[2]];
        const Vec3 outward = dmath::normalized(dmath::cross(b - a, c - a));
        const Vec3 middle = (a + b + c) * (1.0 / 3.0);
        t.material = material_inside(middle - (outward * (0.01 * edge)));
    }
    if (!any) {
        return out;
    }
    return mesh::Solid::from_mesh(m);
}

} // namespace ws::surface
