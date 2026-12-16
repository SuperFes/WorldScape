#include <ws/world/surface.hpp>

#include "support/planets.hpp"

#include <ws/dmath/math.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/generation.hpp>
#include <ws/world/history.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>

using namespace ws::world;
using ws::testing::unwrap;
namespace model = ws::model;
namespace spatial = ws::spatial;

namespace {

ws::terrain_store::TerrainStore store() {
    const auto frame = unwrap(spatial::OctreeFrame::for_planet(
        spatial::WorldPos{},
        spatial::PlanetExtent{.radius_m = 1000.0, .headroom_m = 200.0, .leaf_size_m = 0.25}));
    return unwrap(ws::terrain_store::TerrainStore::create_in_memory({.frame = frame, .seed = 4}));
}

constexpr SurfaceSettings coarse{.edge_m = 2.0, .patch_size_m = 16.0};

} // namespace

TEST_CASE("the generated planet's ground comes in patches that edits change", "[world][surface]") {
    auto s = store();
    const Generated generated = unwrap(generate(s, test::small_planet()));
    CHECK(unwrap(generated_through(s)) == generated.operations);

    OperationCache cache;
    auto surface = unwrap(PlanetSurface::open(s, cache, coarse));
    CHECK(surface.generated_through() == generated.operations);
    const model::Vec3 ground = unwrap(surface.ground_point({.x = 0.3, .y = -0.4, .z = 0.8}));
    CHECK(ws::dmath::length(ground) > 900.0);
    CHECK(ws::dmath::length(ground) < 1100.0);

    const auto cells = unwrap(surface.cells_around(ground, 1.0));
    REQUIRE_FALSE(cells.empty());
    const auto key = cells.front();
    const auto before = unwrap(surface.patch(key));
    CHECK(surface.counters().built == 1);

    const auto edited =
        unwrap(record(s,
                      model::ShapeOp{.shape = model::Sphere{.centre = ground, .radius = 3.0},
                                     .combine = model::Combine::Subtract},
                      1));
    // The edit follows generation, so it is applied rather than taken as generated.
    CHECK(unwrap(generated_through(s)) == generated.operations);
    const auto after = unwrap(surface.patch(key));
    CHECK(surface.counters().edits == 1);
    CHECK(after.volume() < before.volume());

    // Opened again, the stored patch is read through the edit.
    auto again = unwrap(PlanetSurface::open(s, cache, coarse));
    CHECK(unwrap(again.patch(key)).mesh() == after.mesh());
    CHECK(again.counters().read == 1);
    CHECK(again.counters().edits == 0);
    const auto stored = unwrap(s.get_patch(key));
    CHECK((stored.has_value() && stored->edit_sequence == edited));

    CHECK_FALSE(surface.patch(unwrap(key.parent())));

    const auto exported = unwrap(export_ground(surface, {.x = 0.3, .y = -0.4, .z = 0.8}, 1.0));
    CHECK(exported.triangles > 0);
    CHECK(exported.ply.size() > exported.triangles * 13);
    CHECK_FALSE(export_ground(surface, {.x = 0.3, .y = -0.4, .z = 0.8}, 0.0));
}

TEST_CASE("a surface needs a generated planet and patches the octree has", "[world][surface]") {
    auto s = store();
    OperationCache cache;
    CHECK(generated_through(s).error().code == ws::ErrorCode::NotFound);
    CHECK(PlanetSurface::open(s, cache, coarse).error().code == ws::ErrorCode::NotFound);
    CHECK_FALSE(PlanetSurface::open(s, cache, {.edge_m = 2.0, .patch_size_m = 10.0}));
    CHECK_FALSE(PlanetSurface::open(s, cache, {.edge_m = 0.0, .patch_size_m = 16.0}));
}
