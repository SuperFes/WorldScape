#include <ws/mesh/solid.hpp>

#include <manifold/manifold.h>

#include <cmath>
#include <cstdint>
#include <format>
#include <limits>
#include <string_view>
#include <utility>

namespace ws::mesh {

namespace {

std::string_view describe(manifold::Manifold::Error error) noexcept {
    using E = manifold::Manifold::Error;
    switch (error) {
    case E::NoError:
        return "no error";
    case E::NonFiniteVertex:
        return "a vertex is not finite";
    case E::NotManifold:
        return "the mesh is not a closed manifold";
    case E::VertexOutOfBounds:
        return "a triangle uses a vertex that does not exist";
    case E::PropertiesWrongLength:
        return "vertex properties have the wrong length";
    case E::MissingPositionProperties:
        return "vertex positions are missing";
    case E::MergeVectorsDifferentLengths:
    case E::MergeIndexOutOfBounds:
        return "vertex merge lists are inconsistent";
    case E::TransformWrongLength:
    case E::RunIndexWrongLength:
    case E::FaceIDWrongLength:
        return "mesh metadata has the wrong length";
    case E::InvalidConstruction:
        return "invalid construction";
    case E::ResultTooLarge:
        return "the result is too large";
    case E::InvalidTangents:
        return "invalid tangents";
    case E::Cancelled:
        return "cancelled";
    }
    return "unknown error";
}

// Forces evaluation, so the stored solid is a finished leaf that concurrent readers never mutate.
Result<std::shared_ptr<const manifold::Manifold>> finish(manifold::Manifold solid,
                                                         std::string_view what) {
    const manifold::Manifold::Error status = solid.Status();
    if (status != manifold::Manifold::Error::NoError) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{} failed: {}", what, describe(status)));
    }
    return std::make_shared<const manifold::Manifold>(std::move(solid));
}

// Materials travel as face IDs, which Manifold carries through booleans untouched. Faces it
// creates itself, such as the cap of a split, come back with face ID 0, so materials are offset by
// one to tell those apart.
constexpr std::uint64_t cap_face = 0;

std::uint64_t face_of(MaterialId material) noexcept {
    return std::uint64_t{material} + 1;
}

manifold::MeshGL64 to_manifold_mesh(const TriangleMesh& mesh) {
    manifold::MeshGL64 out;
    out.numProp = 3;
    out.vertProperties.reserve(mesh.positions.size() * 3);
    for (const dmath::Vec3& p : mesh.positions) {
        out.vertProperties.insert(out.vertProperties.end(), {p.x, p.y, p.z});
    }
    out.triVerts.reserve(mesh.triangles.size() * 3);
    out.faceID.reserve(mesh.triangles.size());
    for (const Triangle& t : mesh.triangles) {
        out.triVerts.insert(out.triVerts.end(), {t.corners[0], t.corners[1], t.corners[2]});
        out.faceID.push_back(face_of(t.material));
    }
    return out;
}

TriangleMesh from_manifold_mesh(const manifold::MeshGL64& mesh, MaterialId cap_material) {
    TriangleMesh out;
    const std::size_t stride = mesh.numProp;
    const std::size_t vertices = stride == 0 ? 0 : mesh.vertProperties.size() / stride;
    out.positions.reserve(vertices);
    for (std::size_t v = 0; v < vertices; ++v) {
        out.positions.push_back(dmath::Vec3{.x = mesh.vertProperties.at((v * stride) + 0),
                                            .y = mesh.vertProperties.at((v * stride) + 1),
                                            .z = mesh.vertProperties.at((v * stride) + 2)});
    }
    const std::size_t triangles = mesh.triVerts.size() / 3;
    out.triangles.reserve(triangles);
    for (std::size_t t = 0; t < triangles; ++t) {
        const std::uint64_t face = mesh.faceID.empty() ? cap_face : mesh.faceID.at(t);
        out.triangles.push_back(Triangle{
            .corners = {static_cast<std::uint32_t>(mesh.triVerts.at((t * 3) + 0)),
                        static_cast<std::uint32_t>(mesh.triVerts.at((t * 3) + 1)),
                        static_cast<std::uint32_t>(mesh.triVerts.at((t * 3) + 2))},
            .material = face == cap_face ? cap_material : static_cast<MaterialId>(face - 1)});
    }
    return out;
}

bool finite(const dmath::Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

manifold::vec3 to_manifold(const dmath::Vec3& v) noexcept {
    return {v.x, v.y, v.z};
}

} // namespace

Solid::Solid() : solid_{std::make_shared<const manifold::Manifold>()} {}

Solid::Solid(std::shared_ptr<const manifold::Manifold> solid) noexcept : solid_{std::move(solid)} {}

Result<Solid> Solid::from_mesh(const TriangleMesh& mesh) {
    if (Status valid = validate(mesh); !valid) {
        return std::unexpected{std::move(valid).error()};
    }
    if (!is_closed(mesh)) {
        return make_error(ErrorCode::InvalidArgument, "mesh is not closed");
    }
    return finish(manifold::Manifold{to_manifold_mesh(mesh)}, "building a solid")
        .transform([](auto solid) { return Solid{std::move(solid)}; });
}

Result<Solid> Solid::box(const dmath::Vec3& min, const dmath::Vec3& max, MaterialId material) {
    if (!finite(min) || !finite(max) || min.x >= max.x || min.y >= max.y || min.z >= max.z) {
        return make_error(ErrorCode::InvalidArgument, "box needs finite min < max on every axis");
    }
    TriangleMesh mesh;
    // Corner i takes max on axis k when bit k of i is set.
    for (std::uint32_t i = 0; i < 8; ++i) {
        mesh.positions.push_back(dmath::Vec3{.x = (i & 1U) != 0 ? max.x : min.x,
                                             .y = (i & 2U) != 0 ? max.y : min.y,
                                             .z = (i & 4U) != 0 ? max.z : min.z});
    }
    constexpr std::array<std::array<std::uint32_t, 3>, 12> faces{{
        {0, 4, 6},
        {0, 6, 2}, // -x
        {1, 3, 7},
        {1, 7, 5}, // +x
        {0, 1, 5},
        {0, 5, 4}, // -y
        {2, 6, 7},
        {2, 7, 3}, // +y
        {0, 2, 3},
        {0, 3, 1}, // -z
        {4, 5, 7},
        {4, 7, 6}, // +z
    }};
    for (const auto& corners : faces) {
        mesh.triangles.push_back(Triangle{.corners = corners, .material = material});
    }
    return from_mesh(mesh);
}

Result<Solid> Solid::sphere(const dmath::Vec3& center, double radius, int segments,
                            MaterialId material) {
    if (!finite(center) || !std::isfinite(radius) || radius <= 0.0 || segments < 4) {
        return make_error(ErrorCode::InvalidArgument,
                          "sphere needs a finite center, positive radius and at least 4 segments");
    }
    const manifold::Manifold shape =
        manifold::Manifold::Sphere(radius, manifold::CircularQuality{.segments = segments})
            .Translate(to_manifold(center));
    // Rebuilt from the mesh so it carries its material and full double precision.
    return from_mesh(from_manifold_mesh(shape.GetMeshGL64(), material));
}

Result<Solid> Solid::capsule(const dmath::Vec3& a, const dmath::Vec3& b, double radius,
                             int segments, MaterialId material) {
    if (!finite(a) || !finite(b) || !std::isfinite(radius) || radius <= 0.0 || segments < 4) {
        return make_error(ErrorCode::InvalidArgument,
                          "capsule needs finite ends, positive radius and at least 4 segments");
    }
    const manifold::Manifold ball =
        manifold::Manifold::Sphere(radius, manifold::CircularQuality{.segments = segments});
    // Hulled about the origin, where its precision is finest, then moved into place.
    const manifold::Manifold shape =
        manifold::Manifold::Hull({ball, ball.Translate(to_manifold(b - a))})
            .Translate(to_manifold(a));
    auto hull = finish(shape, "capsule hull");
    if (!hull) {
        return std::unexpected{std::move(hull.error())};
    }
    return from_mesh(from_manifold_mesh((*hull)->GetMeshGL64(), material));
}

Result<Solid> Solid::united(const Solid& other) const {
    return finish(*solid_ + *other.solid_, "union").transform([](auto solid) {
        return Solid{std::move(solid)};
    });
}

Result<Solid> Solid::subtracted(const Solid& other) const {
    return finish(*solid_ - *other.solid_, "subtraction").transform([](auto solid) {
        return Solid{std::move(solid)};
    });
}

Result<Solid> Solid::intersected(const Solid& other) const {
    return finish(*solid_ ^ *other.solid_, "intersection").transform([](auto solid) {
        return Solid{std::move(solid)};
    });
}

Result<Solid::Halves> Solid::split(const Plane& plane, MaterialId cap_material) const {
    const double length = dmath::length(plane.normal);
    if (!finite(plane.normal) || !std::isfinite(plane.offset) || !(length > 0.0) ||
        !std::isfinite(length)) {
        return make_error(ErrorCode::InvalidArgument, "split plane needs a finite, nonzero normal");
    }
    auto [front, back] =
        solid_->SplitByPlane(to_manifold(plane.normal / length), plane.offset / length);
    auto front_done = finish(std::move(front), "split");
    if (!front_done) {
        return std::unexpected{std::move(front_done).error()};
    }
    auto back_done = finish(std::move(back), "split");
    if (!back_done) {
        return std::unexpected{std::move(back_done).error()};
    }
    // Caps come back unmarked; give them their material while the halves are still Manifold's.
    auto front_capped = from_mesh(from_manifold_mesh((*front_done)->GetMeshGL64(), cap_material));
    if (!front_capped) {
        return std::unexpected{std::move(front_capped).error()};
    }
    auto back_capped = from_mesh(from_manifold_mesh((*back_done)->GetMeshGL64(), cap_material));
    if (!back_capped) {
        return std::unexpected{std::move(back_capped).error()};
    }
    return Halves{.front = std::move(*front_capped), .back = std::move(*back_capped)};
}

TriangleMesh Solid::mesh() const {
    return canonical(from_manifold_mesh(solid_->GetMeshGL64(), 0));
}

bool Solid::empty() const {
    return solid_->IsEmpty();
}

std::size_t Solid::triangle_count() const {
    return solid_->NumTri();
}

double Solid::volume() const {
    return solid_->Volume();
}

} // namespace ws::mesh
