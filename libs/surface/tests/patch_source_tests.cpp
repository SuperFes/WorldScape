#include <ws/surface/patch_source.hpp>

#include <ws/dmath/math.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <vector>

using namespace ws::surface;
using namespace ws::model;
using ws::geodesic::Lattice;
using ws::testing::unwrap;

namespace {

constexpr double radius = 1000.0;
constexpr std::uint8_t depth = 8; // 16 m cells under a 4096 m root

ws::terrain_store::PlanetIdentity planet() {
    return {.frame = unwrap(ws::spatial::OctreeFrame::for_planet(
                {}, {.radius_m = radius, .headroom_m = 200.0, .leaf_size_m = 0.25})),
            .seed = 1};
}

std::vector<Operation> operations() {
    return {ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                    .combine = Combine::Add,
                    .material = 1},
            Displace{.seed = 5,
                     .anchor = Anchor::Surface,
                     .pattern = Pattern::Rolling,
                     .amplitude = 4.0,
                     .wavelength = 50.0,
                     .octaves = 4,
                     .gain = 0.5,
                     .reference_radius = radius}};
}

Evaluator whole_planet() {
    return Evaluator(operations(),
                     Sector{.axis = {.z = 1.0},
                            .cone = std::numbers::pi,
                            .radii = {.lo = radius - 50.0, .hi = radius + 50.0}},
                     1.0);
}

Lattice lattice() {
    return unwrap(Lattice::create(Lattice::level_for(1.0 / radius)));
}

// The cell of the source's depth on the ground along a direction.
ws::spatial::CellKey cell_on_ground(const ws::terrain_store::TerrainStore& store, Vec3 direction) {
    const Vec3 p = ws::dmath::normalized(direction) * radius;
    return unwrap(
        store.planet().frame.cell_at(unwrap(ws::spatial::position_from_metres(p)), depth));
}

} // namespace

TEST_CASE("a patch is built once and read after", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    auto source =
        unwrap(PatchSource::create(store, whole_planet(), lattice(), {.recipe = 7, .cap = 0}));
    const auto key = cell_on_ground(store, {.x = 0.3, .y = 0.5, .z = 0.8});
    const auto built = unwrap(source.ground(key));
    CHECK_FALSE(built.empty());
    CHECK(source.counters().built == 1);
    CHECK(unwrap(store.stats()).patch_count == 1);
    const auto read = unwrap(source.ground(key));
    CHECK(source.counters().read == 1);
    CHECK(source.counters().built == 1);
    CHECK(read.mesh() == built.mesh());
}

TEST_CASE("a patch from another recipe is built again", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    const auto key = cell_on_ground(store, {.x = -0.6, .y = 0.1, .z = 0.4});
    auto first = unwrap(PatchSource::create(store, whole_planet(), lattice(), {.recipe = 1}));
    const auto before = unwrap(first.ground(key));
    auto second = unwrap(PatchSource::create(store, whole_planet(), lattice(), {.recipe = 2}));
    CHECK(unwrap(second.ground(key)).mesh() == before.mesh());
    CHECK(second.counters().stale == 1);
    CHECK(second.counters().built == 1);
    const auto stored = unwrap(store.get_patch(key));
    CHECK((stored.has_value() && stored->recipe == 2));
}

TEST_CASE("a damaged stored patch is reported, not used", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    const auto key = cell_on_ground(store, {.y = 1.0});
    REQUIRE(store.put_patch({.key = key, .recipe = 3, .data = {std::byte{1}, std::byte{2}}}));
    auto source = unwrap(PatchSource::create(store, whole_planet(), lattice(), {.recipe = 3}));
    const auto ground = source.ground(key);
    REQUIRE_FALSE(ground);
    CHECK(ground.error().code == ws::ErrorCode::Corrupt);
}

TEST_CASE("recipes differ with what patches are built from", "[surface][source]") {
    const std::vector<std::byte> a{std::byte{1}, std::byte{2}};
    const std::vector<std::byte> b{std::byte{1}, std::byte{3}};
    CHECK(patch_recipe(a, 15) == patch_recipe(a, 15));
    CHECK(patch_recipe(a, 15) != patch_recipe(b, 15));
    CHECK(patch_recipe(a, 15) != patch_recipe(a, 16));
}
