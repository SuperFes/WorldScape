#pragma once

#include <ws/core/result.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/geodesic/lattice.hpp>
#include <ws/mesh/solid.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/surface/export.hpp>
#include <ws/surface/patch_source.hpp>
#include <ws/terrain_store/terrain_store.hpp>
#include <ws/world/operation_cache.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace ws::world {

struct SurfaceSettings {
    // No edge of the ground's facets is longer than this, in metres.
    double edge_m = 0.5;
    // Each patch fills a cell of this edge, a power of two metres.
    double patch_size_m = 32.0;
};

// The generated planet's ground as patches of mesh, one per cell of the patch size, built from its
// history the first time each is asked for and kept in its store.
class PlanetSurface {
public:
    // The surface of the planet in `store`, which must have been generated. Its history is decoded
    // through `cache`, which must hold this store's history alone.
    [[nodiscard]] static Result<PlanetSurface> open(terrain_store::TerrainStore& store,
                                                    OperationCache& cache,
                                                    const SurfaceSettings& settings);

    // The ground in a cell of depth(), every edit since generation applied.
    [[nodiscard]] Result<mesh::Solid> patch(spatial::CellKey key);
    // The ground in each of the cells, in their order, built on up to `threads` threads (zero:
    // one per hardware thread).
    [[nodiscard]] Result<std::vector<mesh::Solid>> patches(std::span<const spatial::CellKey> keys,
                                                           unsigned threads);
    [[nodiscard]] std::uint8_t depth() const noexcept { return depth_; }
    // Where the ground stands along `direction`, as generated.
    [[nodiscard]] Result<dmath::Vec3> ground_point(const dmath::Vec3& direction) const;
    // The cells of depth() within `extent` metres of `point` on every axis.
    [[nodiscard]] Result<std::vector<spatial::CellKey>> cells_around(const dmath::Vec3& point,
                                                                     double extent) const;
    [[nodiscard]] surface::PatchSource::Counters counters() const noexcept;
    // How many operations generation recorded, which edits follow.
    [[nodiscard]] std::uint64_t generated_through() const noexcept { return generated_through_; }

private:
    PlanetSurface(terrain_store::TerrainStore& store, model::Evaluator field,
                  surface::PatchSource source, std::uint8_t depth,
                  std::uint64_t generated_through) noexcept;

    terrain_store::TerrainStore* store_;
    model::Evaluator field_;
    surface::PatchSource source_;
    // What sources made for other threads have done.
    surface::PatchSource::Counters elsewhere_;
    std::uint8_t depth_ = 0;
    std::uint64_t generated_through_ = 0;
};

// The ground within `extent` metres of where it stands along `direction`, as a PLY file laid out
// about that point and coloured as maps colour its materials.
// Its patches are built on up to `threads` threads (zero: one per hardware thread).
[[nodiscard]] Result<surface::Exported> export_ground(PlanetSurface& surface,
                                                      const dmath::Vec3& direction, double extent,
                                                      unsigned threads);

} // namespace ws::world
