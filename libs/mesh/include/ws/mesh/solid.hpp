#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/mesh/triangle_mesh.hpp>

#include <cstddef>
#include <memory>

namespace manifold {
class Manifold;
}

namespace ws::mesh {

// Points p with dot(normal, p) == offset. The normal need not be unit length.
struct Plane {
    dmath::Vec3 normal;
    double offset = 0.0;
};

// A closed, manifold volume. Every operation yields another closed solid or an error; none can
// leave holes or self-intersections behind. Materials ride on triangles and survive booleans.
// Immutable, cheap to copy, and safe to read from several threads at once.
class Solid {
public:
    // Encloses nothing.
    Solid();

    // Fails unless the mesh is valid and closed.
    [[nodiscard]] static Result<Solid> from_mesh(const TriangleMesh& mesh);
    [[nodiscard]] static Result<Solid> box(const dmath::Vec3& min, const dmath::Vec3& max,
                                           MaterialId material);
    // `segments` around the equator; the sphere is inscribed in the exact one.
    [[nodiscard]] static Result<Solid> sphere(const dmath::Vec3& center, double radius,
                                              int segments, MaterialId material);

    // Every point within `radius` of the segment from a to b: the hull of the spheres at its
    // ends, so a and b may coincide.
    [[nodiscard]] static Result<Solid> capsule(const dmath::Vec3& a, const dmath::Vec3& b,
                                               double radius, int segments, MaterialId material);
    [[nodiscard]] Result<Solid> united(const Solid& other) const;
    [[nodiscard]] Result<Solid> subtracted(const Solid& other) const;
    [[nodiscard]] Result<Solid> intersected(const Solid& other) const;

    struct Halves;
    // Both halves share the cut exactly: each gains a cap of `cap_material` lying in the plane,
    // and the vertices along the cut are identical in both.
    [[nodiscard]] Result<Halves> split(const Plane& plane, MaterialId cap_material) const;

    // Canonical (see canonical()), so equal solids give equal meshes.
    [[nodiscard]] TriangleMesh mesh() const;

    [[nodiscard]] bool empty() const;
    [[nodiscard]] std::size_t triangle_count() const;
    [[nodiscard]] double volume() const;

private:
    explicit Solid(std::shared_ptr<const manifold::Manifold> solid) noexcept;

    // Always fully evaluated, so concurrent readers never trigger Manifold's lazy evaluation.
    std::shared_ptr<const manifold::Manifold> solid_;
};

struct Solid::Halves {
    // The side the plane's normal points toward.
    Solid front;
    Solid back;
};

} // namespace ws::mesh
