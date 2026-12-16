#pragma once

#include <ws/core/result.hpp>
#include <ws/geodesic/lattice.hpp>
#include <ws/mesh/triangle_mesh.hpp>

#include <span>
#include <vector>

namespace ws::surface {

using LatticeTriangle = geodesic::Lattice::Triangle;
using LatticeVertex = geodesic::Lattice::Vertex;

// The region grown by every triangle around each vertex where it touches itself, until none
// does: its outline is then loops that never meet, as a closed solid standing on it needs. Sorted.
[[nodiscard]] std::vector<LatticeTriangle> without_pinches(const geodesic::Lattice& lattice,
                                                           std::vector<LatticeTriangle> region);

// The corners of the triangles, each once, sorted.
[[nodiscard]] std::vector<LatticeVertex> corners_of(const geodesic::Lattice& lattice,
                                                    std::span<const LatticeTriangle> triangles);

// A closed solid standing on lattice triangles, as seen from the planet's centre: on top each
// corner at its radius, given in the order corners_of() lists them, and each triangle of its
// material; beneath, a floor at `floor_radius`; around the region's outline, walls straight down
// to the floor, the walls and floor of `base`. Every radius must lie above the floor, which must
// lie above the centre; the triangles must leave no pinches and not cover the whole sphere.
[[nodiscard]] Result<mesh::TriangleMesh> column(const geodesic::Lattice& lattice,
                                                std::span<const LatticeTriangle> triangles,
                                                std::span<const mesh::MaterialId> materials,
                                                std::span<const double> radii, double floor_radius,
                                                mesh::MaterialId base);

} // namespace ws::surface
