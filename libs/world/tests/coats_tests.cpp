#include <ws/world/coats.hpp>

#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/testing/unwrap.hpp>
#include <ws/world/materials.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cstdint>
#include <vector>

using namespace ws::world;
using ws::climate::Biome;
using ws::climate::Classified;
using ws::dmath::Vec3;
using ws::geodesic::CellId;
using ws::geodesic::Grid;
using ws::testing::unwrap;

namespace {

constexpr double radius = 1000.0;

// Patches of three biomes around scattered seeds, an island of desert in one with a lake of sea
// inside it, so coats must paint over and inside one another.
Biome patch(const Vec3& p) {
    ws::dmath::Rng rng{3};
    std::uint32_t nearest = 0;
    double best = -2.0;
    for (std::uint32_t i = 0; i < 14; ++i) {
        const Vec3 seed =
            ws::dmath::normalized(Vec3{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()});
        const double d = ws::dmath::dot(p, seed);
        if (d > best) {
            best = d;
            nearest = i;
        }
    }
    const double from_island =
        ws::dmath::dot(p, ws::dmath::normalized(Vec3{.x = 0.3, .y = -0.5, .z = 0.8}));
    if (from_island > 0.995) {
        return Biome::Shelf;
    }
    if (from_island > 0.97) {
        return Biome::HotDesert;
    }
    constexpr std::array<Biome, 3> kinds{Biome::TemperateForest, Biome::Tundra, Biome::Savanna};
    return kinds.at(nearest % 3);
}

std::vector<Classified> classify(const Grid& grid) {
    std::vector<Classified> out(grid.cell_count());
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        out[c] = {.biome = patch(grid.centre(c)), .margin = 1.0};
    }
    return out;
}

CoatSettings settings() {
    return {.radius_m = radius, .band_m = 50.0, .depth_m = 2.0, .leaf_size_m = 0.25, .seed = 9};
}

std::vector<ws::model::Operation> painted(const Coats& coats) {
    std::vector<ws::model::Operation> ops{
        ws::model::ShapeOp{.shape = ws::model::Sphere{.centre = {}, .radius = radius},
                           .combine = ws::model::Combine::Add,
                           .material = bedrock}};
    ops.insert(ops.end(), coats.paints.begin(), coats.paints.end());
    return ops;
}

} // namespace

TEST_CASE("biome coats paint each region's ground with its biome", "[world][coats]") {
    const Grid grid = unwrap(Grid::create(16));
    const auto cells = classify(grid);
    const Coats coats = biome_coats(grid, cells, settings());
    CHECK(coats.dropped == 0);
    REQUIRE(coats.paints.size() == coats.regions);
    // The largest region coats everything first.
    CHECK(coats.paints.front().loop == nullptr);
    for (std::size_t i = 1; i < coats.paints.size(); ++i) {
        REQUIRE(coats.paints[i].loop != nullptr);
    }

    // Away from borders, the ground is the nearest cell's biome; at the bedrock below, bedrock.
    const auto ops = painted(coats);
    ws::dmath::Rng rng{12};
    int checked = 0;
    for (int i = 0; i < 600; ++i) {
        const Vec3 p =
            ws::dmath::normalized(Vec3{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()});
        const CellId nearest = grid.nearest(p);
        bool interior = true;
        for (const CellId n : grid.neighbours(nearest)) {
            interior = interior && cells[n].biome == cells[nearest].biome;
        }
        if (!interior) {
            continue;
        }
        ++checked;
        REQUIRE(ws::model::evaluate(ops, p * (radius - 1.0), 0.0).material ==
                surface_material(cells[nearest].biome));
        REQUIRE(ws::model::evaluate(ops, p * (radius - 3.0), 0.0).material == bedrock);
    }
    CHECK(checked > 300);
}

TEST_CASE("one biome everywhere is one coat", "[world][coats]") {
    const Grid grid = unwrap(Grid::create(6));
    const std::vector<Classified> cells(grid.cell_count(),
                                        Classified{.biome = Biome::Tundra, .margin = 2.0});
    const Coats coats = biome_coats(grid, cells, settings());
    REQUIRE(coats.paints.size() == 1);
    CHECK(coats.paints[0].loop == nullptr);
    CHECK(coats.paints[0].material == surface_material(Biome::Tundra));
}

TEST_CASE("biome coats are deterministic", "[world][coats][determinism]") {
    const Grid grid = unwrap(Grid::create(10));
    const Coats coats = biome_coats(grid, classify(grid), settings());
    std::uint64_t h = 0xcbf29ce484222325ULL;
    const auto mix = [&](std::uint64_t v) { h = (h ^ v) * 0x100000001b3ULL; };
    for (const auto& paint : coats.paints) {
        mix(paint.material);
        mix(paint.seed);
        mix(static_cast<std::uint64_t>(paint.octaves));
        mix(std::bit_cast<std::uint64_t>(paint.wavelength));
        if (paint.loop) {
            for (const auto& v : paint.loop->vertices()) {
                mix(std::bit_cast<std::uint64_t>(v.direction.x));
                mix(std::bit_cast<std::uint64_t>(v.direction.y));
                mix(std::bit_cast<std::uint64_t>(v.direction.z));
                mix(std::bit_cast<std::uint64_t>(v.width));
            }
        }
    }
    INFO("hash " << h);
    CHECK(h == 0x940589c4fd09aabfULL);
}
