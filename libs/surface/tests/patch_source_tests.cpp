#include <ws/surface/patch_source.hpp>

#include <ws/dmath/math.hpp>
#include <ws/mesh/sheet.hpp>
#include <ws/model/operation_codec.hpp>
#include <ws/spatial/neighbours.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cstddef>
#include <tuple>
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
                            .radii = {.lo = 0.0, .hi = radius + 50.0}},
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

// Records `op` in the store's edit log, bounded by everything it can change.
std::uint64_t record(ws::terrain_store::TerrainStore& store, const Operation& op) {
    const auto encoded = unwrap(encode(op));
    // Clipped to the planet's octree, as an influence may reach everywhere.
    const Box b = influence(op);
    const double reach = 2.0 * radius;
    const auto clip = [reach](const Vec3& p) {
        return Vec3{.x = std::clamp(p.x, -reach, reach),
                    .y = std::clamp(p.y, -reach, reach),
                    .z = std::clamp(p.z, -reach, reach)};
    };
    const auto lo = unwrap(ws::spatial::position_from_metres(clip(b.min)));
    const auto hi = unwrap(ws::spatial::position_from_metres(clip(b.max)));
    return unwrap(store.append_edit({.author = 1,
                                     .kind = static_cast<std::uint16_t>(encoded.kind),
                                     .bounds = {.min = lo, .max = hi},
                                     .payload = encoded.payload}));
}

PatchSource::Settings settings(std::uint64_t recipe = 7) {
    return {.recipe = recipe, .generated_through = 0, .edit_edge = 0.5};
}

// The cell's share of the solid ground.
double volume(const ws::terrain_store::TerrainStore& store, ws::spatial::CellKey key,
              const Patch& patch) {
    const auto cell = store.planet().frame.bounds(key);
    const ws::mesh::BoxBounds box{.min = unwrap(ws::spatial::relative_metres(cell.min, {})),
                                  .max = unwrap(ws::spatial::relative_metres(cell.max, {}))};
    constexpr ws::mesh::MaterialId closing = 999;
    return ws::mesh::signed_volume(
        unwrap(ws::mesh::close_in_box(patch.ground, box, patch.solid_corners, closing)));
}

} // namespace

TEST_CASE("a patch is built once and read after", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    auto source = unwrap(PatchSource::create(store, whole_planet(), lattice(), {.recipe = 7}));
    const auto key = cell_on_ground(store, {.x = 0.3, .y = 0.5, .z = 0.8});
    const auto built = unwrap(source.ground(key));
    CHECK_FALSE(built.ground.triangles.empty());
    CHECK(source.counters().built == 1);
    CHECK(unwrap(store.stats()).patch_count == 1);
    const auto read = unwrap(source.ground(key));
    CHECK(source.counters().read == 1);
    CHECK(source.counters().built == 1);
    CHECK(read == built);
}

TEST_CASE("a cell above the ground is kept empty and read back empty", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    auto source = unwrap(PatchSource::create(store, whole_planet(), lattice(), settings()));
    const Vec3 sky = ws::dmath::normalized(Vec3{.x = 0.3, .y = 0.5, .z = 0.8}) * (radius + 100.0);
    const auto key =
        unwrap(store.planet().frame.cell_at(unwrap(ws::spatial::position_from_metres(sky)), depth));
    CHECK(unwrap(source.ground(key)) == Patch{});
    CHECK(unwrap(source.ground(key)) == Patch{});
    CHECK(source.counters().read == 1);
}

TEST_CASE("a patch from another recipe is built again", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    const auto key = cell_on_ground(store, {.x = -0.6, .y = 0.1, .z = 0.4});
    auto first = unwrap(PatchSource::create(store, whole_planet(), lattice(), {.recipe = 1}));
    const auto before = unwrap(first.ground(key));
    auto second = unwrap(PatchSource::create(store, whole_planet(), lattice(), {.recipe = 2}));
    CHECK(unwrap(second.ground(key)) == before);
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

TEST_CASE("edits recorded since a patch was stored are applied to it once", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    auto source = unwrap(PatchSource::create(store, whole_planet(), lattice(), settings()));
    const Vec3 up = ws::dmath::normalized({.x = 0.2, .y = 0.7, .z = 0.6});
    const auto key = cell_on_ground(store, up);
    const auto before = unwrap(source.ground(key));
    const auto sequence =
        record(store, ShapeOp{.shape = Sphere{.centre = up * radius, .radius = 3.0},
                              .combine = Combine::Subtract});
    const auto after = unwrap(source.ground(key));
    CHECK(source.counters().edits == 1);
    CHECK(volume(store, key, after) < volume(store, key, before));
    const auto stored = unwrap(store.get_patch(key));
    CHECK((stored.has_value() && stored->edit_sequence == sequence));
    // Read again, nothing is applied twice.
    CHECK(unwrap(source.ground(key)) == after);
    CHECK(source.counters().edits == 1);
    // Built afresh, the same edits make the same patch.
    auto fresh = unwrap(PatchSource::create(store, whole_planet(), lattice(), settings(8)));
    CHECK(unwrap(fresh.ground(key)) == after);
    CHECK(fresh.counters().built == 1);
    CHECK(fresh.counters().edits == 1);
}

TEST_CASE("neighbouring patches edited apart still meet exactly", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    auto source = unwrap(PatchSource::create(store, whole_planet(), lattice(), settings()));
    const Vec3 up = ws::dmath::normalized({.x = -0.3, .y = 0.2, .z = 0.9});
    const auto a = cell_on_ground(store, up);
    const auto b = unwrap(ws::spatial::face_neighbour(a, ws::spatial::Face::PosX));
    std::ignore = unwrap(source.ground(a));
    std::ignore = unwrap(source.ground(b));
    const auto seam = unwrap(ws::spatial::relative_metres(store.planet().frame.bounds(b).min, {}));
    const Vec3 at{.x = seam.x + 0.3, .y = (up * radius).y, .z = (up * radius).z};
    record(store,
           ShapeOp{.shape = Sphere{.centre = at, .radius = 4.0}, .combine = Combine::Subtract});
    record(store, ShapeOp{.shape = Capsule{.a = at + Vec3{.x = -5.0, .z = 3.0},
                                           .b = at + Vec3{.x = 5.0, .y = 2.0, .z = 3.0},
                                           .radius = 1.5},
                          .combine = Combine::Add,
                          .material = 9});
    const auto ma = unwrap(source.ground(a)).ground;
    const auto mb = unwrap(source.ground(b)).ground;
    CHECK(source.counters().edits == 4);
    const auto on_seam = [&](const ws::mesh::TriangleMesh& m) {
        std::vector<Vec3> out;
        for (const Vec3& p : m.positions) {
            if (p.x == seam.x) {
                out.push_back(p);
            }
        }
        std::ranges::sort(out, [](const Vec3& p, const Vec3& q) {
            return std::tie(p.y, p.z) < std::tie(q.y, q.z);
        });
        return out;
    };
    const auto sa = on_seam(ma);
    CHECK(sa.size() > 10);
    CHECK(sa == on_seam(mb));
}

TEST_CASE("edits a patch cannot take are refused", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    auto source = unwrap(PatchSource::create(store, whole_planet(), lattice(), settings()));
    const Vec3 up{.x = 1.0};
    const auto key = cell_on_ground(store, up);
    Displace rough = std::get<Displace>(operations()[1]);
    rough.anchor = Anchor::Volume;
    record(store, rough);
    const auto ground = source.ground(key);
    REQUIRE_FALSE(ground);
    CHECK(ground.error().code == ws::ErrorCode::Unsupported);
}

TEST_CASE("edits up to the generation's last are not applied again", "[surface][source]") {
    auto store = unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));
    const Vec3 up = ws::dmath::normalized({.y = -1.0, .z = 0.2});
    const auto key = cell_on_ground(store, up);
    const auto generated =
        record(store, ShapeOp{.shape = Sphere{.centre = up * radius, .radius = 3.0},
                              .combine = Combine::Subtract});
    PatchSource::Settings s = settings();
    s.generated_through = generated;
    auto source = unwrap(PatchSource::create(store, whole_planet(), lattice(), s));
    auto plain = unwrap(PatchSource::create(store, whole_planet(), lattice(), settings(9)));
    const auto with = unwrap(source.ground(key));
    CHECK(source.counters().edits == 0);
    CHECK(volume(store, key, unwrap(plain.ground(key))) < volume(store, key, with));
}
