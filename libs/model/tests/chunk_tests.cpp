#include <ws/model/chunk.hpp>

#include "support/loops.hpp"

#include <ws/dmath/random.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/spatial/octree_frame.hpp>
#include <ws/spatial/units.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

using namespace ws::model;
using ws::testing::unwrap;
namespace terrain = ws::terrain;
namespace spatial = ws::spatial;

namespace {

constexpr terrain::MaterialId rock = 1;
constexpr terrain::MaterialId soil = 2;
constexpr terrain::MaterialId ore = 3;
constexpr double radius = 1000.0;

terrain::ChunkLayout layout() {
    const auto frame = unwrap(spatial::OctreeFrame::for_planet(
        spatial::WorldPos{},
        spatial::PlanetExtent{.radius_m = radius, .headroom_m = 200.0, .leaf_size_m = 0.25}));
    return unwrap(terrain::ChunkLayout::create(frame));
}

Displace hills() {
    return Displace{.seed = 5,
                    .anchor = Anchor::Surface,
                    .pattern = Pattern::Rolling,
                    .amplitude = 40.0,
                    .wavelength = 400.0,
                    .octaves = 8,
                    .gain = 0.5,
                    .reference_radius = radius};
}

std::vector<Operation> world() {
    return {ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                    .combine = Combine::Add,
                    .material = rock},
            hills()};
}

spatial::CellKey chunk_at(const terrain::ChunkLayout& l, const Vec3& p, std::uint8_t depth) {
    const auto world_pos = unwrap(spatial::position_from_metres(p));
    return unwrap(l.chunk_at(world_pos, depth));
}

// A point on the surface of world() above `direction`.
Vec3 surface_point(const Vec3& direction) {
    const Vec3 up = ws::dmath::normalized(direction);
    const std::vector<Operation> ops = world();
    const double offset = evaluate(ops, up * radius, 0.0).distance;
    return up * (radius - offset);
}

// Every sample of the chunk from the whole history, with no narrowing.
std::vector<terrain::Sample> reference(const terrain::ChunkLayout& l, spatial::CellKey key,
                                       const std::vector<Operation>& ops) {
    const ChunkFrame frame = unwrap(chunk_frame(l, key));
    std::vector<terrain::Sample> out;
    out.reserve(terrain::chunk_volume);
    for (unsigned z = 0; z < terrain::chunk_edge; ++z) {
        for (unsigned y = 0; y < terrain::chunk_edge; ++y) {
            for (unsigned x = 0; x < terrain::chunk_edge; ++x) {
                const Vec3 p = frame.samples.min + (Vec3{.x = static_cast<double>(x),
                                                         .y = static_cast<double>(y),
                                                         .z = static_cast<double>(z)} *
                                                    frame.spacing);
                const FieldSample f = evaluate(ops, p, frame.spacing);
                const terrain::Distance d = terrain::quantize_distance(f.distance / frame.spacing);
                out.push_back(terrain::Sample{
                    .distance = d, .material = d <= 0 ? f.material : terrain::material_none});
            }
        }
    }
    return out;
}

bool same(const terrain::ChunkSamples& samples, const std::vector<terrain::Sample>& expected) {
    for (unsigned z = 0; z < terrain::chunk_edge; ++z) {
        for (unsigned y = 0; y < terrain::chunk_edge; ++y) {
            for (unsigned x = 0; x < terrain::chunk_edge; ++x) {
                if (samples.at(x, y, z) != expected[terrain::ChunkSamples::index(x, y, z)]) {
                    return false;
                }
            }
        }
    }
    return true;
}

} // namespace

TEST_CASE("chunks clear of the surface are stored as one sample", "[model][chunk]") {
    const auto l = layout();
    const std::vector<Operation> ops = world();
    const std::uint8_t finest = l.finest_depth();
    const auto sky = unwrap(
        sample_chunk(l, chunk_at(l, Vec3{.x = 0, .y = 0, .z = radius + 150.0}, finest), ops));
    REQUIRE(sky.is_uniform());
    CHECK(sky.uniform_value() == terrain::open_space);
    const auto deep =
        unwrap(sample_chunk(l, chunk_at(l, Vec3{.x = 0, .y = 0, .z = radius / 2}, finest), ops));
    REQUIRE(deep.is_uniform());
    CHECK(deep.uniform_value() ==
          terrain::Sample{.distance = terrain::distance_min, .material = rock});
}

TEST_CASE("surface chunks hold the model's samples", "[model][chunk]") {
    const auto l = layout();
    const std::vector<Operation> ops = world();
    for (const std::uint8_t depth : {std::uint8_t{4}, l.finest_depth()}) {
        const auto key = chunk_at(l, surface_point({.x = 0.2, .y = 0.7, .z = 0.4}), depth);
        const auto samples = unwrap(sample_chunk(l, key, ops));
        REQUIRE_FALSE(samples.is_uniform());
        CHECK(same(samples, reference(l, key, ops)));
        bool solid = false;
        bool open = false;
        for (const terrain::Sample& s : samples.dense()) {
            solid = solid || s.distance <= 0;
            open = open || s.distance > 0;
            REQUIRE((s.distance <= 0) == (s.material != terrain::material_none));
        }
        CHECK(solid);
        CHECK(open);
    }
}

TEST_CASE("leaving out distant operations never changes a chunk", "[model][chunk]") {
    const auto l = layout();
    std::vector<Operation> ops = world();
    ws::dmath::Rng rng{71};
    // Mounds and pits scattered over the whole planet, blended and sharp, between two global
    // displacements so later operations widen what can still matter.
    for (int i = 0; i < 120; ++i) {
        const double x = rng.normal();
        const double y = rng.normal();
        const double z = rng.normal();
        const Vec3 at = ws::dmath::normalized(Vec3{.x = x, .y = y, .z = z}) * radius;
        const double size = rng.uniform(2.0, 40.0);
        const double blend = rng.uniform(0.0, 8.0);
        ops.emplace_back(ShapeOp{.shape = Sphere{.centre = at, .radius = size},
                                 .combine = (i % 3 == 0) ? Combine::Subtract : Combine::Add,
                                 .blend = blend,
                                 .material = soil});
        if (i % 10 == 5) {
            ops.emplace_back(Uplift{.loop = test::ring(at, rng.uniform(0.005, 0.05),
                                                       3 + static_cast<int>(rng.below(20)),
                                                       rng.uniform(2.0, 30.0)),
                                    .height = rng.uniform(-30.0, 30.0),
                                    .reference_radius = radius,
                                    .band = 80.0});
        }
        if (i % 10 == 7) {
            ops.emplace_back(SurfacePaint{.loop = test::ring(at, rng.uniform(0.005, 0.05),
                                                             3 + static_cast<int>(rng.below(20)),
                                                             rng.uniform(2.0, 30.0)),
                                          .material = ore,
                                          .depth = rng.uniform(0.5, 8.0),
                                          .reference_radius = radius,
                                          .band = 80.0,
                                          .seed = rng.next(),
                                          .wavelength = rng.uniform(1.0, 10.0),
                                          .octaves = 5});
        }
        if (i == 60) {
            Displace extra = hills();
            extra.seed = 99;
            extra.amplitude = 6.0;
            extra.wavelength = 30.0;
            ops.emplace_back(extra);
        }
    }
    int narrowed = 0;
    for (int i = 0; i < 4; ++i) {
        const double x = rng.normal();
        const double y = rng.normal();
        const double z = rng.normal();
        const std::uint8_t depth = (i % 2 == 0) ? l.finest_depth() : std::uint8_t{6};
        const auto key = chunk_at(l, surface_point({.x = x, .y = y, .z = z}), depth);
        const ChunkFrame frame = unwrap(chunk_frame(l, key));
        narrowed += relevant_operations(ops, frame).size() < ops.size() ? 1 : 0;
        CHECK(same(unwrap(sample_chunk(l, key, ops)), reference(l, key, ops)));
    }
    CHECK(narrowed > 0);
}

TEST_CASE("erosion keeps the operations whose ground it reads around a chunk", "[model][chunk]") {
    const auto l = layout();
    const Operation planet = ShapeOp{
        .shape = Sphere{.centre = {}, .radius = radius}, .combine = Combine::Add, .material = rock};
    const Erode erode{.seed = 3,
                      .amplitude = 1.0,
                      .wavelength = 400.0,
                      .octaves = 6,
                      .gain = 0.5,
                      .full_slope = 0.05,
                      .foot_height = -10.0,
                      .peak_height = 10.0,
                      .reference_radius = radius};
    // The erosion reads the ground on a lattice 50 m apart, at multiples of 50 m: this chunk's
    // samples read the points from -50 m to 50 m along x.
    const auto key = chunk_at(l, Vec3{.x = -20.0, .z = radius}, l.finest_depth());
    const ChunkFrame frame = unwrap(chunk_frame(l, key));
    REQUIRE(frame.samples.min.x > -25.0);
    REQUIRE(frame.samples.max.x < 25.0);
    // A mound 10 m high beside the chunk, over the lattice point 50 m along x but too far to move
    // the chunk's samples itself.
    const Vec3 centre{.x = frame.samples.max.x + 66.0, .z = radius};
    const Uplift mound{.loop = test::ring(centre, 0.008, 24, 20.0),
                       .height = 10.0,
                       .reference_radius = radius,
                       .band = 20.0};
    const Box near = influence(mound);
    const double gap = std::fmax(near.min.x - frame.samples.max.x, 0.0);
    const double saturation = 128.0 * frame.spacing;
    REQUIRE(gap > saturation + erode.amplitude);
    REQUIRE(gap < lookaround(erode, frame.spacing));

    const std::vector<Operation> ops{planet, mound, erode};
    CHECK(relevant_mask(ops, frame)[1]);
    CHECK_FALSE(relevant_mask(std::vector<Operation>{planet, mound}, frame)[1]);
    const auto worn = unwrap(sample_chunk(l, key, ops));
    CHECK(same(worn, reference(l, key, ops)));
    // Which matters: without the mound the chunk lies on level ground, and nothing wears it.
    const std::vector<Operation> level{planet, erode};
    CHECK_FALSE(same(worn, reference(l, key, level)));
}

TEST_CASE("uplifted and painted chunks hold the model's samples at every depth", "[model][chunk]") {
    const auto l = layout();
    std::vector<Operation> ops = world();
    // A plateau a third of the planet across with a jagged edge, and a basin inside it.
    ops.emplace_back(Uplift{.loop = test::ring({.x = 0.2, .y = 0.1, .z = 1.0}, 0.6, 11, 60.0),
                            .height = 50.0,
                            .reference_radius = radius,
                            .band = 120.0});
    ops.emplace_back(Uplift{.loop = test::ring({.x = 0.1, .y = 0.0, .z = 1.0}, 0.2, 6, 25.0),
                            .height = -35.0,
                            .reference_radius = radius,
                            .band = 120.0});
    // Soil everywhere, and a thin coat of ore across the plateau's edge.
    ops.emplace_back(SurfacePaint{.loop = nullptr,
                                  .material = soil,
                                  .depth = 4.0,
                                  .reference_radius = radius,
                                  .band = 120.0,
                                  .seed = 3,
                                  .wavelength = 20.0,
                                  .octaves = 6});
    ops.emplace_back(
        SurfacePaint{.loop = test::ring({.x = 0.55, .y = 0.1, .z = 1.0}, 0.15, 7, 40.0),
                     .material = ore,
                     .depth = 0.5,
                     .reference_radius = radius,
                     .band = 120.0,
                     .seed = 4,
                     .wavelength = 15.0,
                     .octaves = 8});
    // Chunks inside, outside and across both edges, coarse and fine.
    for (const Vec3& direction :
         {Vec3{.z = 1.0}, Vec3{.x = 0.75, .z = 1.0}, Vec3{.x = 0.3, .z = 1.0},
          Vec3{.x = -1.0, .z = 0.2}, Vec3{.x = 0.62, .y = 0.1, .z = 1.0}}) {
        for (const std::uint8_t depth : {std::uint8_t{2}, std::uint8_t{4}, l.finest_depth()}) {
            const Vec3 up = ws::dmath::normalized(direction);
            const auto key = chunk_at(l, up * (radius + 20.0), depth);
            REQUIRE(same(unwrap(sample_chunk(l, key, ops)), reference(l, key, ops)));
        }
    }
}

TEST_CASE("material deep inside does not depend on distant carving", "[model][chunk]") {
    const auto l = layout();

    // The pit is carved before the ore body is added, far enough above the chunk to be left out
    // of it; the chunk lies deep inside both the planet and the ore.
    const std::vector<Operation> ops{
        ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                .combine = Combine::Add,
                .material = rock},
        ShapeOp{.shape = Sphere{.centre = {.x = 0, .y = 0, .z = radius}, .radius = 50.0},
                .combine = Combine::Subtract},
        ShapeOp{.shape = Sphere{.centre = {.x = 0, .y = 0, .z = 700.0}, .radius = 270.0},
                .combine = Combine::Add,
                .material = ore},
    };
    const auto key = chunk_at(l, Vec3{.x = 0, .y = 0, .z = 700.0}, l.finest_depth());
    CHECK(relevant_operations(ops, unwrap(chunk_frame(l, key))).size() == 2);
    const auto samples = unwrap(sample_chunk(l, key, ops));
    CHECK(same(samples, reference(l, key, ops)));
    REQUIRE(samples.is_uniform());
    CHECK(samples.uniform_value().material == ore);
}

TEST_CASE("coarser chunks show the same ground with less detail", "[model][chunk]") {
    const auto l = layout();
    const std::vector<Operation> ops = world();
    const std::uint8_t fine_depth = l.finest_depth();
    const auto fine_key = chunk_at(l, surface_point({.x = -0.6, .y = 0.1, .z = 0.5}), fine_depth);
    const auto coarse_key = unwrap(fine_key.parent());
    const auto fine = unwrap(sample_chunk(l, fine_key, ops));
    const auto coarse = unwrap(sample_chunk(l, coarse_key, ops));
    const double s = unwrap(chunk_frame(l, fine_key)).spacing;
    // Octaves the coarse chunk leaves out: wavelength under 8 fine spacings (its cutoff fades in
    // from a quarter of its sampling rate).
    const Displace h = hills();
    double total = 0.0;
    double left_out = 0.0;
    double weight = 1.0;
    for (int o = 0; o < h.octaves; ++o) {
        total += weight;
        if (h.wavelength / std::exp2(o) < 8.0 * s) {
            left_out += weight;
        }
        weight *= h.gain;
    }
    const double tolerance = (h.amplitude * left_out / total) + (2.0 * s / 256.0) + 1e-9;
    const spatial::CellCoord fc = fine_key.coord();
    const unsigned ox = (fc.x & 1U) * 16;
    const unsigned oy = (fc.y & 1U) * 16;
    const unsigned oz = (fc.z & 1U) * 16;
    int compared = 0;
    for (unsigned z = 0; z < terrain::chunk_edge; z += 2) {
        for (unsigned y = 0; y < terrain::chunk_edge; y += 2) {
            for (unsigned x = 0; x < terrain::chunk_edge; x += 2) {
                const terrain::Sample f = fine.at(x, y, z);
                const terrain::Sample c = coarse.at(ox + (x / 2), oy + (y / 2), oz + (z / 2));
                if (f.distance == terrain::distance_max || f.distance == terrain::distance_min ||
                    c.distance == terrain::distance_max || c.distance == terrain::distance_min) {
                    continue;
                }
                const double fine_m = terrain::distance_spacings(f.distance) * s;
                const double coarse_m = terrain::distance_spacings(c.distance) * 2.0 * s;
                REQUIRE(std::abs(fine_m - coarse_m) <= tolerance);
                ++compared;
            }
        }
    }
    CHECK(compared > 100);
}

TEST_CASE("chunks deeper than the finest depth are refused", "[model][chunk]") {
    const auto l = layout();
    const auto finest = chunk_at(l, surface_point({.x = 1, .y = 0, .z = 0}), l.finest_depth());
    const auto too_deep = unwrap(finest.child(0));
    CHECK(sample_chunk(l, too_deep, world()).error().code == ws::ErrorCode::InvalidArgument);
}

TEST_CASE("chunk sampling is deterministic", "[model][chunk][determinism]") {
    const auto l = layout();
    const auto key = chunk_at(l, surface_point({.x = 0.3, .y = -0.3, .z = 0.9}), l.finest_depth());
    const auto samples = unwrap(sample_chunk(l, key, world()));
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (const terrain::Sample& s : samples.dense()) {
        h = (h ^ std::bit_cast<std::uint16_t>(s.distance)) * 0x100000001b3ULL;
        h = (h ^ s.material) * 0x100000001b3ULL;
    }
    INFO("hash " << std::to_string(h));
    CHECK(h == 0xef7389570dd9c64eULL);
}
