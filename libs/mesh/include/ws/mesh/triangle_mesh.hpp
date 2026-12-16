#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace ws::mesh {

using MaterialId = std::uint16_t;

struct Triangle {
    // Counter-clockwise seen from outside the solid, i.e. from the side the face looks toward.
    std::array<std::uint32_t, 3> corners{};
    MaterialId material = 0;

    friend bool operator==(const Triangle&, const Triangle&) = default;
};

struct TriangleMesh {
    std::vector<dmath::Vec3> positions;
    std::vector<Triangle> triangles;

    friend bool operator==(const TriangleMesh&, const TriangleMesh&) = default;
};

// Fails when a corner indexes past the positions, a triangle repeats a corner, or a position is
// not finite.
[[nodiscard]] Status validate(const TriangleMesh& mesh);

// The same surface with vertices ordered by position and triangles by corners, each triangle
// starting at its lowest corner. Two meshes of equal geometry then compare equal however the
// library that made them ordered its output. Unreferenced vertices are dropped.
[[nodiscard]] TriangleMesh canonical(const TriangleMesh& mesh);

// Every edge is shared by exactly two triangles that run along it in opposite directions, so the
// surface encloses a volume with no holes, flaps or flipped faces.
[[nodiscard]] bool is_closed(const TriangleMesh& mesh);

// Signed enclosed volume; positive when faces wind outward. Meaningful only for closed meshes.
[[nodiscard]] double signed_volume(const TriangleMesh& mesh);

} // namespace ws::mesh
