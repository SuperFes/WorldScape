#pragma once

#include <ws/core/result.hpp>
#include <ws/mesh/triangle_mesh.hpp>

#include <cstddef>

namespace ws::mesh {

struct SimplifyOptions {
    // Stop once the mesh is down to this many triangles...
    std::size_t target_triangles = 0;
    // ...or once going further would move the surface more than this, in mesh units.
    double max_error = 0.0;
};

struct Simplified {
    TriangleMesh mesh;
    // How far the surface moved at most, in mesh units.
    double error = 0.0;
};

// Fewer triangles over the same vertices. Open borders and the borders between materials never
// move, so a simplified patch still meets its neighbours exactly and materials keep their outlines.
[[nodiscard]] Result<Simplified> simplify(const TriangleMesh& mesh, const SimplifyOptions& options);

} // namespace ws::mesh
