#include <ws/surface/lod_source.hpp>

#include <ws/dmath/math.hpp>
#include <ws/model/operation_codec.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <map>
#include <numbers>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

using namespace ws::surface;
using namespace ws::model;
using ws::testing::unwrap;

namespace {

constexpr double radius = 1000.0;
constexpr std::uint8_t depth = 8; // 16 m patches under a 4096 m root

ws::terrain_store::PlanetIdentity planet() {
    return {.frame = unwrap(ws::spatial::OctreeFrame::for_planet(
                {}, {.radius_m = radius, .headroom_m = 200.0, .leaf_size_m = 0.25})),
            .seed = 1};
}

Evaluator whole_planet() {
    return Evaluator(std::vector<Operation>{ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                                                    .combine = Combine::Add,
                                                    .material = 1},
                                            Displace{.seed = 5,
                                                     .anchor = Anchor::Surface,
                                                     .pattern = Pattern::Rolling,
                                                     .amplitude = 4.0,
                                                     .wavelength = 50.0,
                                                     .octaves = 4,
                                                     .gain = 0.5,
                                                     .reference_radius = radius}},
                     Sector{.axis = {.z = 1.0},
                            .cone = std::numbers::pi,
                            .radii = {.lo = 0.0, .hi = radius + 50.0}},
                     1.0);
}

ws::geodesic::Lattice lattice() {
    return unwrap(ws::geodesic::Lattice::create(ws::geodesic::Lattice::level_for(1.0 / radius)));
}

const Vec3 up = ws::dmath::normalized({.x = 0.2, .y = 0.7, .z = 0.6});

std::uint64_t record(ws::terrain_store::TerrainStore& store, const Operation& op) {
    const auto encoded = unwrap(encode(op));
    const Box b = influence(op);
    const auto lo = unwrap(ws::spatial::position_from_metres(b.min));
    const auto hi = unwrap(ws::spatial::position_from_metres(b.max));
    return unwrap(store.append_edit({.author = 1,
                                     .kind = static_cast<std::uint16_t>(encoded.kind),
                                     .bounds = {.min = lo, .max = hi},
                                     .payload = encoded.payload}));
}

ws::mesh::ClusterLodOptions options() {
    return {.max_triangles = 64, .max_vertices = 64, .group_size = 4.0};
}

LodSource::Settings settings(std::uint64_t recipe = 11) {
    return {
        .recipe = recipe, .options = options(), .patch_depth = depth, .threads = 1, .prefetch = {}};
}

constexpr std::uint32_t top = 2;

// A box 10 m across on the ground.
ws::mesh::BoxBounds region() {
    const Vec3 centre = up * radius;
    const Vec3 half{.x = 5.0, .y = 5.0, .z = 5.0};
    return {.min = centre - half, .max = centre + half};
}

ws::mesh::View view_from(double height) {
    return {.eye = up * (radius + height), .pixels_per_unit = 1000.0, .pixel_error = 0.5};
}

// Everything one test needs, kept together so the sources' references stay valid.
struct World {
    ws::terrain_store::TerrainStore store =
        unwrap(ws::terrain_store::TerrainStore::create_in_memory(planet()));

    PatchSource patches(std::uint64_t recipe = 7) {
        return unwrap(PatchSource::create(store, whole_planet(), lattice(),
                                          {.recipe = recipe, .generated_through = 0}));
    }
};

using Point = std::tuple<double, double, double>;

Point point(const Vec3& p) {
    return {p.x, p.y, p.z};
}

std::map<std::pair<Point, Point>, int> edges(const std::vector<DrawnCluster>& drawn) {
    std::map<std::pair<Point, Point>, int> out;
    for (const DrawnCluster& d : drawn) {
        const auto& m = d.cluster.mesh;
        for (const ws::mesh::Triangle& t : m.triangles) {
            for (std::size_t k = 0; k < 3; ++k) {
                ++out[{point(m.positions.at(t.corners.at(k))),
                       point(m.positions.at(t.corners.at((k + 1) % 3)))}];
            }
        }
    }
    return out;
}

std::set<std::pair<Point, Point>> outline(const std::vector<DrawnCluster>& drawn) {
    const auto all = edges(drawn);
    std::set<std::pair<Point, Point>> out;
    for (const auto& [edge, count] : all) {
        if (!all.contains({edge.second, edge.first})) {
            out.insert(edge);
        }
    }
    return out;
}

std::size_t triangles(const std::vector<DrawnCluster>& drawn) {
    std::size_t n = 0;
    for (const DrawnCluster& d : drawn) {
        n += d.cluster.mesh.triangles.size();
    }
    return n;
}

} // namespace

TEST_CASE("any view draws one surface with the same outline", "[surface][lod]") {
    World world;
    auto patches = world.patches();
    auto lod = unwrap(LodSource::create(world.store, patches, settings()));
    const auto close = unwrap(lod.select(view_from(2.0), top, region()));
    const auto far = unwrap(lod.select(view_from(3000.0), top, region()));
    REQUIRE_FALSE(close.empty());
    for (const auto* drawn : {&close, &far}) {
        for (const auto& [edge, count] : edges(*drawn)) {
            CHECK(count == 1);
        }
    }
    // Outlines held fixed at every level: what bounds the drawn surface never moves.
    CHECK(outline(close) == outline(far));
    CHECK(triangles(far) < triangles(close) / 2);
    const bool coarse =
        std::ranges::any_of(far, [](const DrawnCluster& d) { return d.ref.level > 0; });
    CHECK(coarse);
}

TEST_CASE("drawn clusters lie within their error of the patches", "[surface][lod]") {
    World world;
    auto patches = world.patches();
    auto lod = unwrap(LodSource::create(world.store, patches, settings()));
    const auto finest = unwrap(lod.select(view_from(0.5), top, region()));
    ws::mesh::TriangleMesh full;
    for (const DrawnCluster& d : finest) {
        REQUIRE(d.ref.level == 0);
        const auto base = static_cast<std::uint32_t>(full.positions.size());
        full.positions.insert(full.positions.end(), d.cluster.mesh.positions.begin(),
                              d.cluster.mesh.positions.end());
        for (ws::mesh::Triangle t : d.cluster.mesh.triangles) {
            for (std::uint32_t& c : t.corners) {
                c += base;
            }
            full.triangles.push_back(t);
        }
    }
    const ws::mesh::NearestTriangles near{full};
    for (const double height : {30.0, 300.0, 3000.0}) {
        for (const DrawnCluster& d : unwrap(lod.select(view_from(height), top, region()))) {
            for (const Vec3& p : d.cluster.mesh.positions) {
                CHECK(unwrap(near.nearest(p)).distance <= d.cluster.error + 1e-9);
            }
        }
    }
}

TEST_CASE("groups are built once and read after", "[surface][lod]") {
    World world;
    auto patches = world.patches();
    std::vector<DrawnCluster> first;
    {
        auto lod = unwrap(LodSource::create(world.store, patches, settings()));
        first = unwrap(lod.select(view_from(300.0), top, region()));
        CHECK(lod.counters().built > 0);
        CHECK(lod.counters().read == 0);
    }
    auto again = unwrap(LodSource::create(world.store, patches, settings()));
    CHECK(unwrap(again.select(view_from(300.0), top, region())) == first);
    CHECK(again.counters().built == 0);
    CHECK(again.counters().read > 0);

    auto other = unwrap(LodSource::create(world.store, patches, settings(12)));
    CHECK(unwrap(other.select(view_from(300.0), top, region())) == first);
    CHECK(other.counters().stale > 0);
    CHECK(other.counters().read == 0);
}

TEST_CASE("an edit rebuilds only the groups it reaches", "[surface][lod]") {
    World world;
    auto patches = world.patches();
    std::vector<DrawnCluster> before;
    std::size_t built = 0;
    {
        auto lod = unwrap(LodSource::create(world.store, patches, settings()));
        before = unwrap(lod.select(view_from(1.0), top, region()));
        built = lod.counters().built;
    }
    // A pit near one corner of the region.
    const Vec3 corner = region().min + Vec3{.x = 2.0, .y = 2.0, .z = 2.0};
    const Vec3 at = ws::dmath::normalized(corner) * radius;
    record(world.store,
           ShapeOp{.shape = Sphere{.centre = at, .radius = 2.0}, .combine = Combine::Subtract});
    auto edited_patches = world.patches();
    auto lod = unwrap(LodSource::create(world.store, edited_patches, settings()));
    const auto after = unwrap(lod.select(view_from(1.0), top, region()));
    CHECK(after != before);
    CHECK(lod.counters().read > 0);
    CHECK(lod.counters().stale > 0);
    CHECK(lod.counters().built < built);
    CHECK(lod.counters().kept > 0);
    for (const auto& [edge, count] : edges(after)) {
        CHECK(count == 1);
    }
    // Built afresh from the edited patches, the same groups come out.
    auto rebuilt = unwrap(LodSource::create(world.store, edited_patches, settings(13)));
    CHECK(unwrap(rebuilt.select(view_from(1.0), top, region())) == after);
}

TEST_CASE("groups come out the same on any number of threads", "[surface][lod]") {
    World one;
    auto one_patches = one.patches();
    auto serial = unwrap(LodSource::create(one.store, one_patches, settings()));
    World many;
    auto many_patches = many.patches();
    LodSource::Settings spread = settings();
    spread.threads = 4;
    auto parallel = unwrap(LodSource::create(many.store, many_patches, spread));
    CHECK(unwrap(parallel.select(view_from(5.0), top, region())) ==
          unwrap(serial.select(view_from(5.0), top, region())));
    CHECK(parallel.counters().built == serial.counters().built);
}

TEST_CASE("patches are handed to the prefetch before they are read", "[surface][lod]") {
    World world;
    auto patches = world.patches();
    std::size_t asked = 0;
    std::set<ws::spatial::CellKey> seen;
    LodSource::Settings with = settings();
    with.prefetch = [&](std::span<const ws::spatial::CellKey> keys) -> ws::Status {
        ++asked;
        for (const auto& k : keys) {
            CHECK(k.depth() == depth);
            CHECK(seen.insert(k).second);
        }
        return {};
    };
    auto lod = unwrap(LodSource::create(world.store, patches, with));
    REQUIRE_FALSE(unwrap(lod.select(view_from(30.0), top, region())).empty());
    CHECK(asked > 0);
    CHECK(seen.size() >= lod.counters().patches / 2);
}
