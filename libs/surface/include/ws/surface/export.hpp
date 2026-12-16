#pragma once

#include <ws/core/result.hpp>
#include <ws/mesh/triangle_mesh.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <vector>

namespace ws::surface {

using Colour = std::array<std::uint8_t, 3>;
using Palette = std::function<Colour(mesh::MaterialId)>;

struct Exported {
    // A binary PLY file.
    std::vector<std::byte> ply;
    std::size_t vertices = 0;
    std::size_t triangles = 0;
    // Vertices standing exactly where one of another patch, or the same, already stood with the
    // same material, and so joined to it.
    std::size_t joined = 0;
};

// The shown faces of the patches as one mesh for tools such as Blender: in metres about `origin`,
// east along x, north along y and up from the planet's centre along z, coloured by material.
// Faces of `cap` are where patches meet and are left out; vertices at the same place with the same
// material are joined, so patches meeting exactly make one surface.
[[nodiscard]] Result<Exported> export_ply(std::span<const mesh::TriangleMesh> patches,
                                          const dmath::Vec3& origin, mesh::MaterialId cap,
                                          const Palette& palette);

} // namespace ws::surface
