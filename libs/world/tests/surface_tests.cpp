#include <ws/world/surface.hpp>

#include "support/planets.hpp"

#include <ws/dmath/math.hpp>
#include <ws/mesh/sheet.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/generation.hpp>
#include <ws/world/history.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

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

// The cell's share of the solid ground.
double solid_volume(const ws::terrain_store::TerrainStore& s, spatial::CellKey key,
                    const ws::surface::Patch& patch) {
    const auto cell = s.planet().frame.bounds(key);
    const ws::mesh::BoxBounds box{.min = unwrap(spatial::relative_metres(cell.min, {})),
                                  .max = unwrap(spatial::relative_metres(cell.max, {}))};
    return ws::mesh::signed_volume(
        unwrap(ws::mesh::close_in_box(patch.ground, box, patch.solid_corners, 999)));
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
    CHECK(solid_volume(s, key, after) < solid_volume(s, key, before));

    // Opened again, the stored patch is read through the edit.
    auto again = unwrap(PlanetSurface::open(s, cache, coarse));
    CHECK(unwrap(again.patch(key)) == after);
    CHECK(again.counters().read == 1);
    CHECK(again.counters().edits == 0);
    const auto stored = unwrap(s.get_patch(key));
    CHECK((stored.has_value() && stored->edit_sequence == edited));

    CHECK_FALSE(surface.patch(unwrap(key.parent())));

    const auto exported = unwrap(export_ground(surface, {.x = 0.3, .y = -0.4, .z = 0.8}, 1.0, 2));
    CHECK(exported.triangles > 0);
    CHECK(exported.ply.size() > exported.triangles * 13);
    CHECK_FALSE(export_ground(surface, {.x = 0.3, .y = -0.4, .z = 0.8}, 0.0, 2));
}

TEST_CASE("patches built on many threads are those built one at a time", "[world][surface]") {
    auto one = store();
    auto many = store();
    static_cast<void>(unwrap(generate(one, test::small_planet())));
    static_cast<void>(unwrap(generate(many, test::small_planet())));
    OperationCache one_cache;
    OperationCache many_cache;
    auto alone = unwrap(PlanetSurface::open(one, one_cache, coarse));
    auto together = unwrap(PlanetSurface::open(many, many_cache, coarse));
    const model::Vec3 ground = unwrap(alone.ground_point({.x = -0.5, .y = 0.2, .z = 0.6}));
    const auto cells = unwrap(alone.cells_around(ground, 20.0));
    REQUIRE(cells.size() > 4);

    const auto built = unwrap(together.patches(cells, 4));
    REQUIRE(built.size() == cells.size());
    for (std::size_t i = 0; i < cells.size(); ++i) {
        CHECK(built[i] == unwrap(alone.patch(cells[i])));
    }
    CHECK(together.counters().built == cells.size());
    // Built once, they are read back however many threads ask.
    const auto read = unwrap(together.patches(cells, 3));
    CHECK(together.counters().read == cells.size());
    CHECK(read.front() == built.front());

    std::vector<spatial::CellKey> wrong{cells.front(), unwrap(cells.front().parent())};
    CHECK_FALSE(together.patches(wrong, 2));
}

TEST_CASE("a surface needs a generated planet and patches the octree has", "[world][surface]") {
    auto s = store();
    OperationCache cache;
    CHECK(generated_through(s).error().code == ws::ErrorCode::NotFound);
    CHECK(PlanetSurface::open(s, cache, coarse).error().code == ws::ErrorCode::NotFound);
    CHECK_FALSE(PlanetSurface::open(s, cache, {.edge_m = 2.0, .patch_size_m = 10.0}));
    CHECK_FALSE(PlanetSurface::open(s, cache, {.edge_m = 0.0, .patch_size_m = 16.0}));
}

TEST_CASE("level of detail is exported coarser from further away", "[world][surface][lod]") {
    auto s = store();
    REQUIRE(generate(s, test::small_planet()));
    OperationCache cache;
    auto surface = unwrap(PlanetSurface::open(s, cache, coarse));
    const model::Vec3 where{.x = 0.3, .y = -0.4, .z = 0.8};
    const auto near = unwrap(export_lod(surface, where, 5.0, 2.0, 2));
    const auto far = unwrap(export_lod(surface, where, 5.0, 400.0, 2));
    REQUIRE(near.full_triangles > 0);
    CHECK(near.full_triangles == far.full_triangles);
    const auto drawn = [](const LodExport& e) {
        std::size_t n = 0;
        for (const std::size_t t : e.triangles_by_level) {
            n += t;
        }
        return n;
    };
    CHECK(drawn(far) < drawn(near));
    CHECK(drawn(near) <= near.full_triangles);
    CHECK(far.triangles_by_level.size() > 1);
    CHECK(far.file.triangles == drawn(far));
    // The second export read the groups the first one built.
    CHECK(far.groups.read > 0);
    CHECK(far.groups.built == 0);
    CHECK_FALSE(export_lod(surface, where, 5.0, 0.0, 2));
}
