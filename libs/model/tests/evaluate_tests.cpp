#include <ws/model/evaluate.hpp>

#include "support/loops.hpp"

#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/model/ground.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <string>
#include <utility>
#include <vector>

using namespace ws::model;
using Catch::Approx;

namespace {

constexpr ws::terrain::MaterialId rock = 1;
constexpr ws::terrain::MaterialId soil = 2;
constexpr ws::terrain::MaterialId ore = 3;
constexpr double radius = 1000.0;

Operation planet() {
    return ShapeOp{
        .shape = Sphere{.centre = {}, .radius = radius}, .combine = Combine::Add, .material = rock};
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

// A plateau 0.1 rad (100 m) across the top of the planet, 30 m high with 20 m easing.
Uplift plateau(double height = 30.0) {
    return Uplift{.loop = test::ring({.z = 1.0}, 0.1, 48, 20.0),
                  .height = height,
                  .reference_radius = radius,
                  .band = 80.0};
}

// Wandering up to 8 m from where a point lies, in octaves from 30 m.
Warp wander(std::uint64_t seed = 31) {
    return Warp{.seed = seed, .amplitude = 8.0, .wavelength = 30.0, .octaves = 8};
}

// A valley across the top of the planet, bending once, its bed 10 to 15 m below the ground.
Valley gorge(const test::ValleyShape& shape = {}) {
    return test::valley({{.x = -0.1, .y = 0.02, .z = 1.0},
                         {.x = 0.0, .y = -0.01, .z = 1.0},
                         {.x = 0.12, .y = 0.03, .z = 1.0}},
                        shape);
}

// Soil 3 m deep over the plateau's top, fraying out up to 20 m past a loop 0.1 rad from the pole.
SurfacePaint topsoil(std::shared_ptr<const SurfaceLoop> loop = test::ring({.z = 1.0}, 0.1, 48,
                                                                          20.0)) {
    return SurfacePaint{.loop = std::move(loop),
                        .material = soil,
                        .depth = 3.0,
                        .reference_radius = radius,
                        .band = 100.0,
                        .seed = 77,
                        .wavelength = 10.0,
                        .octaves = 6};
}

// A hollow 3 m deep beside the gorge, bending once.
Hollow pond(const test::HollowShape& shape = {}) {
    return test::hollow({{.x = -0.05, .y = 0.08, .z = 1.0},
                         {.x = 0.02, .y = 0.1, .z = 1.0},
                         {.x = 0.08, .y = 0.06, .z = 1.0}},
                        shape);
}

// Gullies up to 4 m deep from 80 m across, worn fully on slopes over 0.2, reading the slope 10 m
// around.
Erode gullies() {
    return Erode{.seed = 9,
                 .amplitude = 4.0,
                 .wavelength = 80.0,
                 .octaves = 6,
                 .gain = 0.5,
                 .full_slope = 0.2,
                 .foot_height = -20.0,
                 .peak_height = 40.0,
                 .reference_radius = radius};
}

// Sand 2 m deep along the gorge's course, fraying out up to 8 m either side.
SurfacePaint sandbar() {
    SurfacePaint p = topsoil(nullptr);
    std::vector<SurfacePath::Vertex> v;
    for (const SurfacePath::Vertex& g : gorge().course->vertices()) {
        v.push_back({.direction = g.direction, .width = 8.0});
    }
    p.course = std::make_shared<const SurfacePath>(SurfacePath::create(std::move(v)).value());
    p.material = ore;
    p.depth = 2.0;
    return p;
}

Vec3 at_radius(Vec3 direction, double r) {
    return ws::dmath::normalized(direction) * r;
}

// Distance from p to the box; zero inside.
double distance_to(const Box& box, const Vec3& p) {
    const double dx = std::fmax(std::fmax(box.min.x - p.x, 0.0), p.x - box.max.x);
    const double dy = std::fmax(std::fmax(box.min.y - p.y, 0.0), p.y - box.max.y);
    const double dz = std::fmax(std::fmax(box.min.z - p.z, 0.0), p.z - box.max.z);
    return ws::dmath::length(Vec3{.x = dx, .y = dy, .z = dz});
}

} // namespace

TEST_CASE("empty space has no surface", "[model][evaluate]") {
    const FieldSample s = evaluate({}, {.x = 1, .y = 2, .z = 3}, 0.0);
    CHECK(s.distance == far_away);
    CHECK(s.material == ws::terrain::material_none);
}

TEST_CASE("adding a shape makes solid of its material", "[model][evaluate]") {
    const std::vector<Operation> ops{planet()};
    CHECK(evaluate(ops, {0, 0, 990}, 0.0) == FieldSample{.distance = -10.0, .material = rock});
    CHECK(evaluate(ops, {0, 0, 1010}, 0.0).distance == 10.0);
}

TEST_CASE("subtracting carves and keeps the walls' material", "[model][evaluate]") {
    const std::vector<Operation> ops{
        planet(), ShapeOp{.shape = Sphere{.centre = {.x = 0, .y = 0, .z = radius}, .radius = 20.0},
                          .combine = Combine::Subtract}};
    CHECK(evaluate(ops, {0, 0, radius - 10.0}, 0.0).distance == 10.0);
    const FieldSample wall = evaluate(ops, {.x = 0, .y = 0, .z = radius - 30.0}, 0.0);
    CHECK(wall.distance == -10.0);
    CHECK(wall.material == rock);
}

TEST_CASE("intersecting keeps only what is inside the shape", "[model][evaluate]") {
    const std::vector<Operation> ops{
        planet(),
        ShapeOp{.shape = Sphere{.centre = {}, .radius = 500.0}, .combine = Combine::Intersect}};
    CHECK(evaluate(ops, {0, 0, 490}, 0.0).distance == -10.0);
    CHECK(evaluate(ops, {0, 0, 700}, 0.0).distance == 200.0);
}

TEST_CASE("blending rounds seams by at most a quarter of the radius", "[model][evaluate]") {
    const Shape hill = Sphere{.centre = {.x = 0, .y = 0, .z = radius + 50.0}, .radius = 80.0};
    const std::vector<Operation> sharp{
        planet(), ShapeOp{.shape = hill, .combine = Combine::Add, .material = soil}};
    const std::vector<Operation> smooth{
        planet(), ShapeOp{.shape = hill, .combine = Combine::Add, .blend = 40.0, .material = soil}};
    ws::dmath::Rng rng{3};
    for (int i = 0; i < 500; ++i) {
        const double x = rng.uniform(-200.0, 200.0);
        const double z = rng.uniform(900.0, 1200.0);
        const Vec3 p{.x = x, .y = 0.0, .z = z};
        const double a = evaluate(sharp, p, 0.0).distance;
        const double b = evaluate(smooth, p, 0.0).distance;
        REQUIRE(b <= a);
        REQUIRE(b >= a - 10.0);
    }
}

TEST_CASE("surface detail rides with the ground", "[model][evaluate]") {
    const std::vector<Operation> ops{planet(), hills()};
    const Vec3 direction{.x = 0.3, .y = -0.5, .z = 0.8};
    // Along a ray from the centre the displacement is the same at every height: raising the
    // ground beneath carries the same detail with it.
    const double offset = evaluate(ops, at_radius(direction, radius), 0.0).distance;
    for (const double r : {900.0, 980.0, 1030.0, 1100.0}) {
        CHECK(evaluate(ops, at_radius(direction, r), 0.0).distance ==
              Approx(offset + (r - radius)).margin(1e-9));
    }
    CHECK(std::abs(offset) <= 40.0);
}

TEST_CASE("a ramp interpolates between its stops and holds past them", "[model][operation]") {
    CHECK(ramp_scale({}, 123.0) == 1.0);
    const std::vector<RampStop> ramp{{.height = -10.0, .scale = 0.2},
                                     {.height = 0.0, .scale = 0.0},
                                     {.height = 20.0, .scale = 1.0}};
    CHECK(ramp_scale(ramp, -1e9) == 0.2);
    CHECK(ramp_scale(ramp, -10.0) == 0.2);
    CHECK(ramp_scale(ramp, -5.0) == Approx(0.1));
    CHECK(ramp_scale(ramp, 0.0) == 0.0);
    CHECK(ramp_scale(ramp, 5.0) == Approx(0.25));
    CHECK(ramp_scale(ramp, 20.0) == 1.0);
    CHECK(ramp_scale(ramp, 1e9) == 1.0);
}

TEST_CASE("a displacement's ramp scales it by the height of the ground beneath",
          "[model][evaluate]") {
    const Displace plain = hills();
    Displace half = hills();
    half.ramp = {{.height = 0.0, .scale = 0.5}};
    Displace none = hills();
    none.ramp = {{.height = 0.0, .scale = 0.0}};
    // Zero on the bare sphere, full on ground raised 100 m.
    Displace raised = hills();
    raised.ramp = {{.height = 0.0, .scale = 0.0}, {.height = 100.0, .scale = 1.0}};
    const std::vector<Operation> bare_ops{planet()};
    const std::vector<Operation> plain_ops{planet(), plain};
    const std::vector<Operation> half_ops{planet(), half};
    const std::vector<Operation> none_ops{planet(), none};
    const std::vector<Operation> raised_ops{planet(), raised};
    ws::dmath::Rng rng{14};
    for (int i = 0; i < 200; ++i) {
        const double x = rng.normal();
        const double y = rng.normal();
        const double z = rng.normal();
        const Vec3 p = at_radius({.x = x, .y = y, .z = z}, radius);
        const double bare = evaluate(bare_ops, p, 0.0).distance;
        const double full = evaluate(plain_ops, p, 0.0).distance - bare;
        REQUIRE(evaluate(half_ops, p, 0.0).distance - bare == Approx(0.5 * full).margin(1e-9));
        REQUIRE(evaluate(none_ops, p, 0.0).distance == Approx(bare).margin(1e-9));
        REQUIRE(evaluate(raised_ops, p, 0.0).distance == Approx(bare).margin(1e-9));
    }
    // On the plateau's settled top the ground stands 120 m up, so the displacement is whole.
    Uplift high = plateau(120.0);
    high.band = 240.0;
    const Vec3 top = at_radius({.z = 1.0}, radius + 120.0);
    const std::vector<Operation> plateau_plain{planet(), high, plain};
    const std::vector<Operation> plateau_raised{planet(), high, raised};
    CHECK(evaluate(plateau_raised, top, 0.0).distance ==
          Approx(evaluate(plateau_plain, top, 0.0).distance).margin(1e-9));
}

TEST_CASE("a displacement's warp moves where its noise is read along the surface",
          "[model][evaluate]") {
    const Displace plain = hills();
    Displace bent = hills();
    bent.warp = {.seed = 31, .amplitude = 300.0, .wavelength = 2000.0, .octaves = 3};
    REQUIRE(is_valid(bent));
    Displace inside = bent;
    inside.anchor = Anchor::Volume;
    CHECK_FALSE(is_valid(inside));

    const std::vector<Operation> plain_ops{planet(), plain};
    const std::vector<Operation> bent_ops{planet(), bent};
    ws::dmath::Rng rng{17};
    int moved = 0;
    for (int i = 0; i < 200; ++i) {
        const double x = rng.normal();
        const double y = rng.normal();
        const double z = rng.normal();
        const Vec3 p = at_radius({.x = x, .y = y, .z = z}, radius);
        const double d = evaluate(bent_ops, p, 0.0).distance;
        REQUIRE(std::abs(d) <= bent.amplitude);
        moved += d != evaluate(plain_ops, p, 0.0).distance ? 1 : 0;
        // Along the radius the warp moves nothing: the noise is read at the same place.
        const double above =
            evaluate(bent_ops, at_radius({.x = x, .y = y, .z = z}, radius + 7.0), 0.0).distance;
        REQUIRE(above == Approx(d + 7.0).margin(1e-9));
    }
    CHECK(moved > 190);
}

TEST_CASE("ridged displacement only raises", "[model][evaluate]") {
    Displace ridges = hills();
    ridges.pattern = Pattern::Ridged;
    const std::vector<Operation> ops{planet(), ridges};
    ws::dmath::Rng rng{9};
    for (int i = 0; i < 300; ++i) {
        const double x = rng.normal();
        const double y = rng.normal();
        const double z = rng.normal();
        const double d = evaluate(ops, at_radius({.x = x, .y = y, .z = z}, radius), 0.0).distance;
        REQUIRE(d <= 0.0);
        REQUIRE(d >= -40.0);
    }
}

TEST_CASE("coarser sampling leaves out only the finest detail", "[model][evaluate]") {
    const std::vector<Operation> ops{planet(), hills()};
    ws::dmath::Rng rng{21};
    // At 50 m spacing every octave from 25 m down is skipped and the next fades in; what is left
    // out is bounded by the amplitude of those octaves.
    const Displace h = hills();
    double finest_share = 0.0;
    double weight = 1.0;
    double total = 0.0;
    for (int o = 0; o < h.octaves; ++o) {
        const double wavelength = h.wavelength / std::exp2(o);
        total += weight;
        if (wavelength < 200.0) {
            finest_share += weight;
        }
        weight *= h.gain;
    }
    const double left_out = h.amplitude * finest_share / total;
    double largest = 0.0;
    for (int i = 0; i < 300; ++i) {
        const double x = rng.normal();
        const double y = rng.normal();
        const double z = rng.normal();
        const Vec3 p = at_radius({.x = x, .y = y, .z = z}, radius);
        const double difference =
            std::abs(evaluate(ops, p, 50.0).distance - evaluate(ops, p, 0.0).distance);
        REQUIRE(difference <= left_out);
        largest = std::fmax(largest, difference);
    }
    CHECK(largest > 0.0);
}

TEST_CASE("painting changes material, never shape", "[model][evaluate]") {
    const Shape vein =
        Capsule{.a = {.x = 0, .y = 0, .z = 900}, .b = {.x = 0, .y = 0, .z = 1100}, .radius = 5.0};
    const std::vector<Operation> ops{planet(), Paint{.shape = vein, .material = ore}};
    const FieldSample inside = evaluate(ops, {.x = 0, .y = 0, .z = 950}, 0.0);
    CHECK(inside == FieldSample{.distance = -50.0, .material = ore});
    CHECK(evaluate(ops, {10, 0, 950}, 0.0).material == rock);
}

TEST_CASE("surface paints coat the ground to their depth inside their loop", "[model][evaluate]") {
    const std::vector<Operation> ops{planet(), hills(), topsoil()};
    const auto surface_at = [&](const Vec3& direction) {
        // The hills move the ground; find it along the direction.
        double lo = radius - 60.0;
        double hi = radius + 60.0;
        for (int i = 0; i < 60; ++i) {
            const double mid = 0.5 * (lo + hi);
            (evaluate(ops, at_radius(direction, mid), 0.0).distance <= 0.0 ? lo : hi) = mid;
        }
        return lo;
    };
    const Vec3 up{.x = 0.02, .z = 1.0};
    const double ground = surface_at(up);
    CHECK(evaluate(ops, at_radius(up, ground - 1.0), 0.0).material == soil);
    CHECK(evaluate(ops, at_radius(up, ground - 6.0), 0.0).material == rock);
    // Sampled coarsely, a thin coat still reaches every sample of a cell the surface crosses.
    CHECK(evaluate(ops, at_radius(up, ground - 6.0), 10.0).material == soil);
    CHECK(evaluate(ops, at_radius(up, ground - 17.0), 10.0).material == soil);
    CHECK(evaluate(ops, at_radius(up, ground - 18.0), 10.0).material == rock);
    // Open space above it takes the paint too, so the surface between samples is one material.
    CHECK(evaluate(ops, at_radius(up, ground + 1.0), 0.0).material == soil);
    // Beyond the widest fraying, and beyond the band, nothing is painted.
    const Vec3 away = at_radius({.x = 0.2, .z = 1.0}, 1.0);
    CHECK(evaluate(ops, at_radius(away, surface_at(away) - 1.0), 0.0).material == rock);
    CHECK(evaluate(ops, at_radius(up, radius + 150.0), 0.0).material == rock);
}

TEST_CASE("surface paints fray past their loop by at most its width", "[model][evaluate]") {
    const std::vector<Operation> ops{planet(), topsoil()};
    int painted = 0;
    int bare = 0;
    for (int i = 0; i < 400; ++i) {
        const double around = 2.0 * std::numbers::pi * i / 400.0;
        // Half the width past the loop's vertices, which lie at 0.1 rad; edges dip inside.
        const double angle = 0.1 + (10.0 / radius);
        const Vec3 p = at_radius({.x = ws::dmath::sin(angle) * ws::dmath::cos(around),
                                  .y = ws::dmath::sin(angle) * ws::dmath::sin(around),
                                  .z = ws::dmath::cos(angle)},
                                 radius - 1.0);
        (evaluate(ops, p, 0.0).material == soil ? painted : bare) += 1;
        // Well inside, always; past the widest fraying, never.
        const double in = 0.09;
        REQUIRE(evaluate(ops,
                         at_radius({.x = ws::dmath::sin(in) * ws::dmath::cos(around),
                                    .y = ws::dmath::sin(in) * ws::dmath::sin(around),
                                    .z = ws::dmath::cos(in)},
                                   radius - 1.0),
                         0.0)
                    .material == soil);
        const double out = 0.1 + (21.0 / radius);
        REQUIRE(evaluate(ops,
                         at_radius({.x = ws::dmath::sin(out) * ws::dmath::cos(around),
                                    .y = ws::dmath::sin(out) * ws::dmath::sin(around),
                                    .z = ws::dmath::cos(out)},
                                   radius - 1.0),
                         0.0)
                    .material == rock);
    }
    // The border frays: some of the ring is painted and some is not.
    CHECK(painted > 20);
    CHECK(bare > 20);
}

TEST_CASE("surface paints along a course fray out to its width either side", "[model][evaluate]") {
    const std::vector<Operation> ops{planet(), sandbar()};
    int painted = 0;
    int bare = 0;
    for (int i = 0; i < 400; ++i) {
        // Across the course's first arc, which runs along x near y = 0.02 - 0.03 x.
        const double x = -0.09 + (0.08 * i / 400.0);
        const double y = 0.02 - (0.03 * (x + 0.1) / 0.1);
        const auto at = [&](double off) {
            return at_radius({.x = x, .y = y + (off / radius), .z = 1.0}, radius - 0.5);
        };
        (evaluate(ops, at(4.0), 0.0).material == ore ? painted : bare) += 1;
        REQUIRE(evaluate(ops, at(9.0), 0.0).material == rock);
        REQUIRE(evaluate(ops, at(-9.0), 0.0).material == rock);
    }
    CHECK(painted > 20);
    CHECK(bare > 20);
    // A paint holds a loop or a course, never both.
    SurfacePaint both = sandbar();
    both.loop = topsoil().loop;
    CHECK_FALSE(is_valid(both));
}

TEST_CASE("a surface paint without a loop coats the whole surface", "[model][evaluate]") {
    SurfacePaint everywhere = topsoil(nullptr);
    const std::vector<Operation> ops{planet(), everywhere};
    for (const Vec3 d : {Vec3{.x = 1.0}, Vec3{.y = -1.0}, Vec3{.x = 0.3, .z = -1.0}}) {
        CHECK(evaluate(ops, at_radius(d, radius - 2.0), 0.0).material == soil);
        CHECK(evaluate(ops, at_radius(d, radius - 4.0), 0.0).material == rock);
    }
}

TEST_CASE("uplifts raise the ground inside their loop and ease across its width",
          "[model][evaluate]") {
    const std::vector<Operation> flat{planet()};
    const std::vector<Operation> raised{planet(), plateau()};
    const auto height_at = [&](double angle) {
        const Vec3 p = at_radius({.x = ws::dmath::sin(angle), .z = ws::dmath::cos(angle)}, radius);
        return evaluate(flat, p, 0.0).distance - evaluate(raised, p, 0.0).distance;
    };
    CHECK(height_at(0.0) == Approx(30.0));
    CHECK(height_at(0.08) == Approx(30.0));
    // Halfway up at the loop, nothing beyond half the width outside it. The loop is a polygon, so
    // test across one of its vertices, which lie at exactly 0.1 rad.
    CHECK(height_at(0.1) == Approx(15.0));
    CHECK(height_at(0.1 + (10.5 / radius)) == 0.0);
    CHECK(height_at(0.3) == 0.0);

    // Lowering by a negative height, and nothing far above or below the band.
    const std::vector<Operation> lowered{planet(), plateau(-30.0)};
    const Vec3 top{.z = radius};
    CHECK(evaluate(lowered, top, 0.0).distance == Approx(30.0));
    CHECK(evaluate(raised, Vec3{.z = radius + 200.0}, 0.0).distance ==
          evaluate(flat, Vec3{.z = radius + 200.0}, 0.0).distance);
    CHECK(evaluate(raised, Vec3{.z = radius - 200.0}, 0.0).distance ==
          evaluate(flat, Vec3{.z = radius - 200.0}, 0.0).distance);
    // Raised ground keeps the material it rose from.
    CHECK(evaluate(raised, Vec3{.z = radius + 20.0}, 0.0).material == rock);
}

TEST_CASE("uplifts stacked half a width apart build an even incline", "[model][evaluate]") {
    // Rings 20 m apart, each 10 m high and easing over 40 m: a cone rising 0.5 m per metre.
    std::vector<Operation> ops{planet()};
    for (int k = 0; k < 6; ++k) {
        ops.emplace_back(Uplift{.loop = test::ring({.z = 1.0}, 0.05 + (0.02 * k), 512, 40.0),
                                .height = 10.0,
                                .reference_radius = radius,
                                .band = 80.0});
    }
    const std::vector<Operation> flat{planet()};
    const auto height_at = [&](double angle) {
        const Vec3 p = at_radius({.x = ws::dmath::sin(angle), .z = ws::dmath::cos(angle)}, radius);
        return evaluate(flat, p, 0.0).distance - evaluate(ops, p, 0.0).distance;
    };
    // Where every point lies under two overlapping ramps, between the second ring and the fifth.
    for (int i = 0; i <= 24; ++i) {
        const double a = 0.07 + (0.0025 * i);
        CHECK(height_at(a) == Approx(60.0 - (500.0 * (a - 0.04))).margin(0.01));
    }
}

TEST_CASE("a warped uplift's outline wanders by no more than the warp", "[model][evaluate]") {
    Uplift warped = plateau();
    warped.warp = wander();
    const std::vector<Operation> flat{planet()};
    const std::vector<Operation> ops{planet(), warped};
    const auto raised = [&](const Vec3& p) {
        return evaluate(flat, p, 0.0).distance - evaluate(ops, p, 0.0).distance;
    };
    // The plateau's rim lies 100 m from the pole and eases over 20 m: warped by up to 8 m, ground
    // within 82 m is fully raised and ground past 118 m untouched, all the way round.
    std::size_t partly = 0;
    double least = 30.0;
    double most = 0.0;
    for (int i = 0; i < 720; ++i) {
        const double around = 2.0 * std::numbers::pi * i / 720.0;
        const auto at = [&](double metres) {
            const double polar = metres / radius;
            return at_radius({.x = ws::dmath::sin(polar) * ws::dmath::cos(around),
                              .y = ws::dmath::sin(polar) * ws::dmath::sin(around),
                              .z = ws::dmath::cos(polar)},
                             radius);
        };
        REQUIRE(raised(at(81.0)) == Approx(30.0));
        REQUIRE(raised(at(119.0)) == Approx(0.0).margin(1e-9));
        const double rim = raised(at(100.0));
        least = std::min(least, rim);
        most = std::max(most, rim);
        partly += rim > 0.0 && rim < 30.0 ? 1U : 0U;
    }
    // Unwarped, the rim stands at half height all round; warped, it wanders above and below.
    CHECK(partly > 600);
    CHECK(least < 10.0);
    CHECK(most > 20.0);
}

TEST_CASE("uplifts sharing a warp stay nested", "[model][evaluate]") {
    const Uplift inner{.loop = test::ring({.z = 1.0}, 0.05, 64, 10.0),
                       .height = 10.0,
                       .reference_radius = radius,
                       .band = 80.0,
                       .warp = wander()};
    Uplift outer = inner;
    outer.loop = test::ring({.z = 1.0}, 0.07, 64, 10.0);
    const std::vector<Operation> flat{planet()};
    const std::vector<Operation> inner_ops{planet(), inner};
    const std::vector<Operation> outer_ops{planet(), outer};
    ws::dmath::Rng rng{41};
    for (int i = 0; i < 2000; ++i) {
        const Vec3 p =
            at_radius({.x = rng.uniform(-0.1, 0.1), .y = rng.uniform(-0.1, 0.1), .z = 1.0}, radius);
        const double base = evaluate(flat, p, 0.0).distance;
        // Wherever the inner one raises the ground, the outer one raises it at least as much.
        REQUIRE(base - evaluate(inner_ops, p, 0.0).distance <=
                base - evaluate(outer_ops, p, 0.0).distance + 1e-9);
    }
}

TEST_CASE("valleys cut the ground down to their floor and walls", "[model][evaluate]") {
    const std::vector<Operation> flat{planet()};
    const Valley v = test::valley({{.x = -0.1, .z = 1.0}, {.x = 0.1, .z = 1.0}}, {});
    const std::vector<Operation> cut{planet(), v};
    // Ground height above `across` metres off the course at its middle, where the bed is 987.5.
    const auto ground = [&](double across) {
        const Vec3 p = at_radius({.y = ws::dmath::sin(across / radius), .z = 1.0}, radius);
        return radius - evaluate(cut, p, 0.0).distance;
    };
    CHECK(ground(0.0) == Approx(987.5));
    CHECK(ground(4.0) == Approx(987.5));
    // Midway up the walls, which climb 15 m from 5 m to 30 m off the course.
    CHECK(ground(17.5) == Approx(995.0));
    // Where the walls stand above the ground, and beyond the width, nothing is cut.
    CHECK(ground(26.0) == Approx(1000.0));
    CHECK(ground(40.0) == Approx(1000.0));
    // Walls keep the rock they cut into.
    CHECK(evaluate(cut, Vec3{.z = 980.0}, 0.0).material == rock);
    // Nothing is cut beyond the ends of the course but its rounded tips.
    const Vec3 past = at_radius({.x = 0.1 + (40.0 / radius), .z = 1.0}, radius);
    CHECK(evaluate(cut, past, 0.0) == evaluate(flat, past, 0.0));
}

TEST_CASE("overlapping valleys cut to the lower surface, in any order", "[model][evaluate]") {
    const Valley deep = test::valley({{.x = -0.1, .z = 1.0}, {.x = 0.1, .z = 1.0}},
                                     {.bed_from = 980.0, .bed_to = 980.0});
    const Valley shallow = test::valley({{.y = -0.1, .z = 1.0}, {.y = 0.1, .z = 1.0}},
                                        {.bed_from = 992.0, .bed_to = 992.0});
    const std::vector<Operation> one{planet(), deep, shallow};
    const std::vector<Operation> other{planet(), shallow, deep};
    // Where they cross the ground is the deeper floor, not the two cuts added together.
    CHECK(evaluate(one, Vec3{.z = radius}, 0.0).distance == Approx(radius - 980.0));
    ws::dmath::Rng rng{7};
    for (int i = 0; i < 200; ++i) {
        const Vec3 p =
            at_radius({.x = rng.uniform(-0.12, 0.12), .y = rng.uniform(-0.12, 0.12), .z = 1.0},
                      radius + rng.uniform(-30.0, 10.0));
        REQUIRE(evaluate(one, p, 0.0) == evaluate(other, p, 0.0));
    }
}

TEST_CASE("valleys cut nothing above their top", "[model][evaluate]") {
    // Top below the ground: a tunnel along the floor, roofed by the ground above it.
    const Valley tunnel = test::valley({{.x = -0.1, .z = 1.0}, {.x = 0.1, .z = 1.0}},
                                       {.bed_from = 990.0, .bed_to = 990.0, .top_radius = 995.0});
    const std::vector<Operation> ops{planet(), tunnel};
    CHECK(evaluate(ops, Vec3{.z = 992.0}, 0.0).distance > 0.0);
    CHECK(evaluate(ops, Vec3{.z = 997.0}, 0.0).distance < 0.0);
}

TEST_CASE("hollows sink whatever ground lies beneath them", "[model][evaluate]") {
    const Hollow h = test::hollow({{.x = -0.1, .z = 1.0}, {.x = 0.1, .z = 1.0}}, {});
    const std::vector<Operation> flat{planet()};
    const std::vector<Operation> sunk{planet(), h};
    // Ground height above `across` metres off the course at its middle.
    const auto ground = [&](double across) {
        const Vec3 p = at_radius({.y = ws::dmath::sin(across / radius), .z = 1.0}, radius);
        return radius - evaluate(sunk, p, 0.0).distance;
    };
    CHECK(ground(0.0) == Approx(997.0));
    CHECK(ground(3.0) == Approx(997.0));
    // Midway up the walls, which climb from 4 m to 20 m off the course.
    CHECK(ground(12.0) == Approx(998.5));
    CHECK(ground(25.0) == Approx(1000.0));
    // Over rolling hills it sinks the hills as they are, by just as much.
    const std::vector<Operation> hilly{planet(), hills()};
    const std::vector<Operation> hilly_sunk{planet(), hills(), h};
    ws::dmath::Rng rng{23};
    for (int i = 0; i < 100; ++i) {
        const Vec3 p = at_radius(
            {.x = rng.uniform(-0.09, 0.09), .y = rng.uniform(-3.0, 3.0) / radius, .z = 1.0},
            radius + rng.uniform(-20.0, 20.0));
        REQUIRE(evaluate(hilly_sunk, p, 0.0).distance - evaluate(hilly, p, 0.0).distance ==
                Approx(3.0));
    }
    // Nothing past its band.
    const Vec3 deep{.z = radius - 150.0};
    CHECK(evaluate(sunk, deep, 0.0) == evaluate(flat, deep, 0.0));
    // Nor beyond the rounded tips of its course.
    const Vec3 past = at_radius({.x = 0.1 + (30.0 / radius), .z = 1.0}, radius);
    CHECK(evaluate(sunk, past, 0.0) == evaluate(flat, past, 0.0));
}

TEST_CASE("ground raised after a cut never brings back what was cut away", "[model][evaluate]") {
    // Cut to just above the old ground, as rivers cut theirs: above the top the field still
    // measures to the ground cut away beneath it.
    const std::vector<Vec3> course{{.x = -0.1, .z = 1.0}, {.x = 0.1, .z = 1.0}};
    const Valley cut =
        test::valley(course, {.bed_from = 990.0, .bed_to = 990.0, .top_radius = 1002.0});
    Displace ridges = hills();
    ridges.pattern = Pattern::Ridged;
    for (const Operation& mover :
         {Operation{ridges}, Operation{plateau()}, Operation{test::hollow(course, {})}}) {
        const std::vector<Operation> bare{planet(), mover};
        const std::vector<Operation> ops{planet(), cut, mover};
        for (int i = 0; i <= 20; ++i) {
            const Vec3 up = ws::dmath::normalized({.x = -0.05 + (0.005 * i), .z = 1.0});
            // Up the column over the floor the ground ends once, at the floor moved as far as
            // the bare ground is.
            const double lift = -evaluate(bare, up * radius, 0.0).distance;
            REQUIRE(evaluate(ops, up * (990.0 + lift), 0.0).distance == Approx(0.0).margin(1e-9));
            int crossings = 0;
            bool solid = true;
            for (int step = 0; step <= 600; ++step) {
                const double r = 950.0 + (0.25 * step);
                const bool here = evaluate(ops, up * r, 0.0).distance <= 0.0;
                crossings += here != solid ? 1 : 0;
                solid = here;
            }
            REQUIRE(crossings == 1);
        }
    }
}

TEST_CASE("raising the ground carries caves with it", "[model][evaluate]") {
    const Operation cave = ShapeOp{.shape = Sphere{.centre = {.z = 960.0}, .radius = 10.0},
                                   .combine = Combine::Subtract};
    const std::vector<Operation> raised{planet(), cave, plateau()};
    // On the plateau's settled top everything stands 30 m up, the cave too.
    CHECK(evaluate(raised, Vec3{.z = 990.0}, 0.0).distance == Approx(10.0));
    CHECK(evaluate(raised, Vec3{.z = 975.0}, 0.0).distance == Approx(-5.0));
    CHECK(evaluate(raised, Vec3{.z = 960.0}, 0.0).distance < 0.0);
    CHECK(evaluate(raised, Vec3{.z = 1030.0}, 0.0).distance == Approx(0.0).margin(1e-9));
}

TEST_CASE("erosion wears gullies down slopes and leaves level ground alone", "[model][evaluate]") {
    const std::vector<Operation> level{planet()};
    const std::vector<Operation> worn_level{planet(), gullies()};
    // Ground near the pole tilted 0.2 along x: a sphere set off its centre that way.
    const Operation tilted = ShapeOp{.shape = Sphere{.centre = {.x = 200.0}, .radius = radius},
                                     .combine = Combine::Add,
                                     .material = rock};
    const std::vector<Operation> slope{tilted};
    const std::vector<Operation> worn_slope{tilted, gullies()};
    // On the ground above a direction near the pole.
    const auto on = [](const std::vector<Operation>& ops, Vec3 direction) {
        const Vec3 up = ws::dmath::normalized(direction);
        const Vec3 near = up * radius;
        return near - (up * evaluate(ops, near, 0.0).distance);
    };
    ws::dmath::Rng rng{41};
    double across = 0.0;
    double down = 0.0;
    double deepest = 0.0;
    for (int i = 0; i < 300; ++i) {
        const Vec3 d{.x = rng.uniform(-0.1, 0.1), .y = rng.uniform(-0.1, 0.1), .z = 1.0};
        const Vec3 p = on(level, d) + Vec3{.z = rng.uniform(-5.0, 5.0)};
        REQUIRE(std::fabs(evaluate(worn_level, p, 1.0).distance -
                          evaluate(level, p, 1.0).distance) < 1e-9);
        const Vec3 q = on(slope, d);
        const auto wear = [&](const Vec3& at) {
            return evaluate(slope, at, 4.0).distance - evaluate(worn_slope, at, 4.0).distance;
        };
        const double here = wear(q);
        REQUIRE(std::fabs(here) <= gullies().amplitude);
        deepest = std::max(deepest, std::fabs(here));
        across += std::fabs(wear(q + Vec3{.y = 3.0}) - here);
        down += std::fabs(wear(q + Vec3{.x = 3.0}) - here);
    }
    CHECK(deepest > 0.5 * gullies().amplitude);
    CHECK(down < 0.7 * across);
}

TEST_CASE("erosion is continuous where it moves between the points of its lattice",
          "[model][evaluate]") {
    // Hills, whose slope changes across the lattice 10 m apart; its cells change halfway between
    // the points.
    const std::vector<Operation> worn{planet(), hills(), gullies()};
    const Evaluator evaluator{worn,
                              Box{.min = {.x = -60.0, .y = -60.0, .z = radius - 60.0},
                                  .max = {.x = 60.0, .y = 60.0, .z = radius + 60.0}},
                              1.0};
    constexpr double nudge = 1e-4;
    double largest = 0.0;
    for (int n = -4; n < 4; ++n) {
        const double between = (10.0 * n) + 5.0;
        // Crossing from one cell to the next along each axis, near the ground.
        const std::array<std::pair<Vec3, Vec3>, 3> crossings{{
            {{.x = between, .y = -7.0, .z = radius}, {.x = 1.0}},
            {{.x = 3.0, .y = between, .z = radius}, {.y = 1.0}},
            {{.x = 3.0, .y = -7.0, .z = radius + between}, {.z = 1.0}},
        }};
        for (const auto& [at, along] : crossings) {
            const double before = evaluator(at - (along * nudge)).distance;
            const double after = evaluator(at + (along * nudge)).distance;
            largest = std::max(largest, std::fabs(after - before));
        }
    }
    CHECK(largest < 20.0 * nudge);
}

TEST_CASE("eroded ground stands at one height along each direction", "[model][evaluate]") {
    // Deep gullies over hills cut by a gorge and a plateau, whose distances away from the ground
    // run every way: wear read from them must still move the ground along each direction alone.
    Erode deep = gullies();
    deep.amplitude = 20.0;
    const std::vector<Operation> worn{planet(), hills(), plateau(), gorge(), deep};
    const Evaluator field(worn,
                          Sector{.axis = {.z = 1.0},
                                 .cone = 0.15,
                                 .radii = {.lo = radius - 200.0, .hi = radius + 200.0}},
                          1.0);
    REQUIRE(field.height_field());
    ws::dmath::Rng rng{17};
    for (int i = 0; i < 300; ++i) {
        const Vec3 d = ws::dmath::normalized(
            {.x = rng.uniform(-0.12, 0.12), .y = rng.uniform(-0.12, 0.12), .z = 1.0});
        const double g = field.ground(d).value_or(0.0);
        REQUIRE(g > radius - 100.0);
        // Solid below the ground and open above it, all the way through the band wear can move.
        int crossings = 0;
        bool solid = field(d * (g - 60.0)).distance < 0.0;
        for (int step = -59; step <= 60; ++step) {
            const bool now = field(d * (g + step + 0.5)).distance < 0.0;
            crossings += now != solid ? 1 : 0;
            solid = now;
        }
        REQUIRE(crossings == 1);
    }
}

TEST_CASE("erosion is checked and knows how far it looks around", "[model][operation]") {
    CHECK(is_valid(gullies()));
    CHECK(reach(gullies()) == 4.0);
    // Read on a lattice an eighth of the wavelength apart, doubled to no finer than the samples,
    // until the samples are too far apart for any gully to show.
    CHECK(erosion_step(gullies(), 0.0) == 10.0);
    CHECK(erosion_step(gullies(), 10.0) == 10.0);
    CHECK(erosion_step(gullies(), 10.5) == 20.0);
    CHECK(erosion_step(gullies(), 39.0) == 40.0);
    CHECK(erosion_step(gullies(), 40.0) == 0.0);
    const double corner = 1.5 * std::numbers::sqrt3;
    CHECK(lookaround(gullies(), 1.0) == corner * 10.0);
    CHECK(lookaround(gullies(), 40.0) == 0.0);
    CHECK(lookaround(hills(), 1.0) == 0.0);
    // An erosion samples the ground before it on its lattice, so an earlier erosion there reads
    // as far as it does at that spacing; but none sampled finer than half its wavelength.
    Erode broad = gullies();
    broad.wavelength = 400.0;
    const std::vector<Operation> twice{planet(), gullies(), hills(), broad};
    const std::vector<double> fine = lookarounds(twice, 1.0);
    CHECK(fine == std::vector<double>{0.0, corner * 40.0, 0.0, corner * 50.0});
    const std::vector<double> coarse = lookarounds(twice, 45.0);
    CHECK(coarse == std::vector<double>{0.0, 0.0, 0.0, corner * 50.0});
    const std::vector<Operation> alone{planet(), gullies()};
    CHECK(lookarounds(alone, 15.0) == std::vector<double>{0.0, corner * 20.0});
    CHECK(lookaround(pond(), 1.0) == 0.0);
    CHECK(influence(gullies()).is_everywhere());
    Erode flat_crest = gullies();
    flat_crest.peak_height = flat_crest.foot_height;
    CHECK_FALSE(is_valid(flat_crest));
    Erode no_slope = gullies();
    no_slope.full_slope = 0.0;
    CHECK_FALSE(is_valid(no_slope));
    Erode no_octaves = gullies();
    no_octaves.octaves = 0;
    CHECK_FALSE(is_valid(no_octaves));
    Erode wild_ramp = gullies();
    wild_ramp.ramp = {{.height = 0.0, .scale = 1.5}};
    CHECK_FALSE(is_valid(wild_ramp));
}

TEST_CASE("a prepared region evaluates exactly like each point", "[model][evaluate]") {
    const std::vector<Operation> ops{
        planet(),
        hills(),
        plateau(),
        Uplift{.loop = test::ring({.x = 0.1, .z = 1.0}, 0.03, 7, 35.0),
               .height = -12.0,
               .reference_radius = radius,
               .band = 80.0,
               .warp = wander()},
        topsoil(),
        topsoil(test::ring({.x = 0.12, .y = 0.05, .z = 1.0}, 0.02, 5, 12.0)),
        gorge(),
        gorge({.width = 12.0, .floor = 0.0, .rise = 4.0, .bed_from = 1003.0, .bed_to = 996.0}),
        sandbar(),
        pond(),
        pond({.width = 6.0, .floor = 0.0, .depth = 1.5, .band = 20.0}),
        gullies()};
    ws::dmath::Rng rng{19};
    for (int i = 0; i < 60; ++i) {
        const Vec3 c =
            at_radius({.x = rng.uniform(-0.15, 0.15), .y = rng.uniform(-0.15, 0.15), .z = 1.0},
                      radius + rng.uniform(-40.0, 40.0));
        const Box box = Box{.min = c, .max = c}.expanded(rng.uniform(0.5, 40.0));
        const Evaluator field(ops, box, 1.0);
        for (int j = 0; j < 50; ++j) {
            const Vec3 p{.x = rng.uniform(box.min.x, box.max.x),
                         .y = rng.uniform(box.min.y, box.max.y),
                         .z = rng.uniform(box.min.z, box.max.z)};
            REQUIRE(field(p) == evaluate(ops, p, 1.0));
        }
    }
}

TEST_CASE("regions refined from a prepared region evaluate exactly like each point",
          "[model][evaluate]") {
    const std::vector<Operation> ops{
        planet(),
        hills(),
        plateau(),
        Uplift{.loop = test::ring({.x = 0.1, .z = 1.0}, 0.03, 7, 35.0),
               .height = -12.0,
               .reference_radius = radius,
               .band = 80.0,
               .warp = wander()},
        topsoil(),
        topsoil(test::ring({.x = 0.12, .y = 0.05, .z = 1.0}, 0.02, 5, 12.0)),
        gorge(),
        gorge({.width = 12.0, .floor = 0.0, .rise = 4.0, .bed_from = 1003.0, .bed_to = 996.0}),
        sandbar(),
        pond(),
        pond({.width = 6.0, .floor = 0.0, .depth = 1.5, .band = 20.0}),
        gullies()};
    ws::dmath::Rng rng{23};
    for (int i = 0; i < 40; ++i) {
        const Vec3 c =
            at_radius({.x = rng.uniform(-0.15, 0.15), .y = rng.uniform(-0.15, 0.15), .z = 1.0},
                      radius + rng.uniform(-40.0, 40.0));
        const Box box = Box{.min = c, .max = c}.expanded(rng.uniform(5.0, 60.0));
        const Evaluator field(ops, box, 1.0);
        for (int j = 0; j < 6; ++j) {
            // A part of the box, refined once and then again within itself.
            const Vec3 corner{.x = rng.uniform(box.min.x, box.max.x),
                              .y = rng.uniform(box.min.y, box.max.y),
                              .z = rng.uniform(box.min.z, box.max.z)};
            const Box part{.min = corner,
                           .max = {.x = rng.uniform(corner.x, box.max.x),
                                   .y = rng.uniform(corner.y, box.max.y),
                                   .z = rng.uniform(corner.z, box.max.z)}};
            const Evaluator local = field.within(part);
            const Evaluator finer = local.within(Box{.min = part.min, .max = part.min});
            REQUIRE(finer(part.min) == evaluate(ops, part.min, 1.0));
            const FieldBound b = local.bound();
            for (int k = 0; k < 25; ++k) {
                const Vec3 p{.x = rng.uniform(part.min.x, part.max.x),
                             .y = rng.uniform(part.min.y, part.max.y),
                             .z = rng.uniform(part.min.z, part.max.z)};
                const FieldSample at = local(p);
                REQUIRE(at == evaluate(ops, p, 1.0));
                REQUIRE(at.distance >= b.distance.lo);
                REQUIRE(at.distance <= b.distance.hi);
            }
        }
    }
}

namespace {

// A point of the sector: a direction within its cone at a distance within its radii.
Vec3 in_sector(const Sector& s, ws::dmath::Rng& rng) {
    const Vec3 axis = ws::dmath::normalized(s.axis);
    const Vec3 random{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()};
    const Vec3 across = ws::dmath::normalized(random - (axis * ws::dmath::dot(random, axis)));
    const double angle = 0.999 * s.cone * std::sqrt(rng.uniform(0.0, 1.0));
    const Vec3 direction = (axis * std::cos(angle)) + (across * std::sin(angle));
    return ws::dmath::normalized(direction) * rng.uniform(s.radii.lo, s.radii.hi);
}

} // namespace

TEST_CASE("sectors, columns among them, evaluate exactly like each point", "[model][evaluate]") {
    const std::vector<Operation> ops{
        planet(),
        hills(),
        plateau(),
        Uplift{.loop = test::ring({.x = 0.1, .z = 1.0}, 0.03, 7, 35.0),
               .height = -12.0,
               .reference_radius = radius,
               .band = 80.0,
               .warp = wander()},
        topsoil(),
        topsoil(test::ring({.x = 0.12, .y = 0.05, .z = 1.0}, 0.02, 5, 12.0)),
        gorge(),
        gorge({.width = 12.0, .floor = 0.0, .rise = 4.0, .bed_from = 1003.0, .bed_to = 996.0}),
        sandbar(),
        pond(),
        pond({.width = 6.0, .floor = 0.0, .depth = 1.5, .band = 20.0}),
        gullies()};
    ws::dmath::Rng rng{29};
    for (int i = 0; i < 40; ++i) {
        const Vec3 axis{.x = rng.uniform(-0.15, 0.15), .y = rng.uniform(-0.15, 0.15), .z = 1.0};
        const double mid = radius + rng.uniform(-40.0, 40.0);
        const double tall = rng.uniform(0.5, 80.0);
        const Sector sector{.axis = axis,
                            .cone = rng.uniform(0.0, 0.05),
                            .radii = {.lo = mid - tall, .hi = mid + tall}};
        const Evaluator field(ops, sector, 1.0);
        // Narrower in turn: a sector within it, then that sector's column, then a stretch of the
        // column, the same directions with only the radii narrowed.
        const Vec3 inner_axis = in_sector(
            {.axis = axis, .cone = 0.5 * sector.cone, .radii = {.lo = 1.0, .hi = 1.0}}, rng);
        const Sector inner{.axis = inner_axis,
                           .cone = 0.5 * sector.cone * rng.uniform(0.0, 1.0),
                           .radii = {.lo = mid - (0.5 * tall), .hi = mid + tall}};
        const Sector column{.axis = inner_axis, .cone = 0.0, .radii = inner.radii};
        const Sector stretch{
            .axis = inner_axis, .cone = 0.0, .radii = {.lo = mid, .hi = mid + tall}};
        const Evaluator local = field.within(inner);
        const Evaluator line = local.within(column);
        const Evaluator part = line.within(stretch);
        for (const auto& [region, prepared] :
             {std::pair{sector, &field}, std::pair{inner, &local}, std::pair{column, &line},
              std::pair{stretch, &part}}) {
            const FieldBound b = prepared->bound();
            for (int k = 0; k < 25; ++k) {
                const Vec3 p = in_sector(region, rng);
                const FieldSample at = (*prepared)(p);
                REQUIRE(at == evaluate(ops, p, 1.0));
                REQUIRE(at.distance >= b.distance.lo);
                REQUIRE(at.distance <= b.distance.hi);
            }
        }
    }
}

TEST_CASE("a column is prepared by its direction, not by the box around it", "[model][evaluate]") {
    // 12 m outside the plateau's edge, 2 m beyond its easing, a column 80 m tall: a box holding it
    // reaches several metres sideways, into the easing, but no point of the column does.
    const std::vector<Operation> ops{planet(), plateau()};
    const Vec3 d{.x = std::sin(0.112), .z = std::cos(0.112)};
    const Sector column{
        .axis = d, .cone = 0.0, .radii = {.lo = radius - 40.0, .hi = radius + 40.0}};
    const FieldBound b = Evaluator(ops, column, 1.0).bound();
    const FieldBound flat = Evaluator(std::vector<Operation>{planet()}, column, 1.0).bound();
    CHECK(b.distance.lo == flat.distance.lo);
    CHECK(b.distance.hi == flat.distance.hi);
}

TEST_CASE("an uplift settled over a region bounds it by exactly its height", "[model][evaluate]") {
    // Well inside the plateau and within its band, the ground is raised by its full height.
    const std::vector<Operation> ops{planet(), plateau()};
    const Vec3 c{.z = radius + 5.0};
    const FieldBound b = bound(ops, Box{.min = c, .max = c}.expanded(2.0), 1.0);
    const FieldBound flat =
        bound(std::vector<Operation>{planet()}, Box{.min = c, .max = c}.expanded(2.0), 1.0);
    const double h = std::get<Uplift>(ops[1]).height;
    CHECK(b.distance.lo == Approx(flat.distance.lo - h));
    CHECK(b.distance.hi == Approx(flat.distance.hi - h));
}

TEST_CASE("a region holds no solid above where its bounds show it clear, nor far below",
          "[model][evaluate]") {
    const std::vector<Operation> ops{planet(), plateau(), hills()};
    const Interval radii{.lo = radius - 100.0, .hi = radius + 200.0};
    const auto clear = [&](Vec3 axis, double cone, Interval within) {
        return Evaluator(ops, Sector{.axis = axis, .cone = cone, .radii = within}, 1.0)
            .clear_above(0.5);
    };
    // The highest ground in the cone, sampled across it.
    const auto highest = [&](Vec3 axis, double cone) {
        const Vec3 a = ws::dmath::normalized(axis);
        const Vec3 side = ws::dmath::normalized(ws::dmath::cross(a, {.x = 0.3, .y = 1.0}));
        const Vec3 other = ws::dmath::cross(a, side);
        std::vector<Vec3> directions;
        for (int i = -10; i <= 10; ++i) {
            for (int j = -10; j <= 10; ++j) {
                const double u = 0.1 * cone * i;
                const double v = 0.1 * cone * j;
                if ((u * u) + (v * v) <= cone * cone) {
                    directions.push_back(
                        ws::dmath::normalized(a + (side * std::tan(u)) + (other * std::tan(v))));
                }
            }
        }
        double top = 0.0;
        for (const auto& r : ground_radii(ops, directions, radii, 1.0)) {
            REQUIRE(r);
            top = std::max(top, *r);
        }
        return top;
    };
    const double hills_reach = reach(hills());
    // Over the plateau, across its edge and away from it.
    for (const Vec3 axis : {Vec3{.z = 1.0}, Vec3{.x = 0.1, .z = 1.0}, Vec3{.x = 1.0, .z = 0.2}}) {
        const double c = clear(axis, 0.03, radii);
        const double top = highest(axis, 0.03);
        CHECK(c >= top);
        // Bounds know the hills' range, not where in it they stand.
        CHECK(c <= top + (2.0 * hills_reach) + 0.5);
    }
    // The plateau's whole height stands under a cone inside it, and none beyond its easing.
    const std::vector<Operation> bare{planet(), plateau()};
    const auto bare_clear = [&](Vec3 axis) {
        return Evaluator(bare, Sector{.axis = axis, .cone = 0.03, .radii = radii}, 1.0)
            .clear_above(0.5);
    };
    CHECK(bare_clear({.z = 1.0}) == Approx(radius + 30.0).margin(0.5));
    CHECK(bare_clear({.x = 1.0, .z = 1.0}) == Approx(radius).margin(0.5));
    // A region wholly above the ground is clear from its innermost radius; one wholly inside it,
    // nowhere.
    const Interval sky{.lo = radius + 100.0, .hi = radius + 200.0};
    CHECK(clear({.z = 1.0}, 0.03, sky) == sky.lo);
    const Interval rock_only{.lo = radius - 100.0, .hi = radius - 50.0};
    CHECK(clear({.z = 1.0}, 0.03, rock_only) == rock_only.hi);
}

TEST_CASE("an uplift reaches only where its loop leaves something inside", "[model][evaluate]") {
    const Operation up = plateau();
    const Vec3 inside{.z = radius};
    const Vec3 beyond = at_radius({.x = 1.0, .z = 1.0}, radius);
    CHECK(reach_within(up, Box{.min = inside, .max = inside}.expanded(5.0)) == 30.0);
    CHECK(reach_within(up, Box{.min = beyond, .max = beyond}.expanded(5.0)) == 0.0);
    // Far above the band, nothing moves.
    const Vec3 high{.z = radius + 500.0};
    CHECK(reach_within(up, Box{.min = high, .max = high}.expanded(5.0)) == 0.0);
    CHECK(reach_within(Operation{hills()}, Box{.min = beyond, .max = beyond}) == reach(hills()));
}

namespace {

// Rock 30 m deep under a loop, over the soil painted before it.
SurfacePaint deep_rock() {
    SurfacePaint p = topsoil(test::ring({.x = 0.05, .y = -0.03, .z = 1.0}, 0.04, 6, 25.0));
    p.material = rock;
    p.depth = 30.0;
    return p;
}

} // namespace

TEST_CASE("bounds contain every evaluation in the box", "[model][evaluate]") {
    Displace ridges = hills();
    ridges.pattern = Pattern::Ridged;
    ridges.seed = 8;
    const std::vector<Operation> ops{
        planet(),
        hills(),
        ShapeOp{.shape = Capsule{.a = {.x = 0, .y = 0, .z = 980},
                                 .b = {.x = 100, .y = 0, .z = 990},
                                 .radius = 15.0},
                .combine = Combine::Subtract,
                .blend = 6.0},
        ridges,
        ShapeOp{.shape = Sphere{.centre = {.x = 50, .y = 50, .z = 1000}, .radius = 30.0},
                .combine = Combine::Add,
                .blend = 10.0,
                .material = soil},
        Paint{.shape = Sphere{.centre = {.x = 0, .y = 0, .z = 950}, .radius = 60.0},
              .material = ore},
        plateau(),
        plateau(-45.0),
        topsoil(),
        topsoil(nullptr),
        deep_rock(),
        gorge(),
        gorge({.width = 50.0, .floor = 10.0, .rise = 2.0, .top_radius = 1001.0}),
        sandbar(),
        pond(),
        pond({.width = 6.0, .floor = 0.0, .depth = 1.5, .band = 20.0}),
        gullies(),
    };
    ws::dmath::Rng rng{33};
    int certain = 0;
    for (int i = 0; i < 300; ++i) {
        const double cx = rng.uniform(-150.0, 150.0);
        const double cy = rng.uniform(-150.0, 150.0);
        const double cz = rng.uniform(850.0, 1150.0);
        const double size = rng.uniform(1.0, 120.0);
        const Box box =
            Box{.min = {.x = cx, .y = cy, .z = cz}, .max = {.x = cx, .y = cy, .z = cz}}.expanded(
                size);
        const double spacing = rng.uniform(0.0, 20.0);
        const FieldBound b = bound(ops, box, spacing);
        REQUIRE(b.distance.lo <= b.distance.hi);
        certain += b.material.has_value() ? 1 : 0;
        for (int j = 0; j < 40; ++j) {
            const double x = rng.uniform(box.min.x, box.max.x);
            const double y = rng.uniform(box.min.y, box.max.y);
            const double z = rng.uniform(box.min.z, box.max.z);
            const FieldSample s = evaluate(ops, {.x = x, .y = y, .z = z}, spacing);
            REQUIRE(s.distance >= b.distance.lo);
            REQUIRE(s.distance <= b.distance.hi);
            if (b.material) {
                REQUIRE(s.material == *b.material);
            }
        }
    }
    CHECK(certain > 0);
}

TEST_CASE("operations are checked and know their reach", "[model][operation]") {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(is_valid(planet()));
    CHECK(is_valid(Operation{hills()}));
    CHECK_FALSE(is_valid(ShapeOp{.shape = Sphere{}, .combine = Combine::Add}));
    CHECK(is_valid(ShapeOp{.shape = Sphere{}, .combine = Combine::Subtract}));
    CHECK_FALSE(is_valid(ShapeOp{.shape = Sphere{}, .combine = Combine::Subtract, .blend = -1}));
    CHECK_FALSE(
        is_valid(ShapeOp{.shape = Sphere{}, .combine = static_cast<Combine>(7), .material = 1}));
    Displace d = hills();
    d.octaves = 0;
    CHECK_FALSE(is_valid(d));
    d = hills();
    d.wavelength = nan;
    CHECK_FALSE(is_valid(d));
    d = hills();
    d.gain = 1.5;
    CHECK_FALSE(is_valid(d));
    d = hills();
    d.ramp = {{.height = 0.0, .scale = 0.5}, {.height = 40.0, .scale = 1.0}};
    CHECK(is_valid(d));
    // Ground displaced by more than half the amplitude over 10 m could overturn.
    d.ramp = {{.height = 0.0, .scale = 0.5}, {.height = 10.0, .scale = 1.0}};
    CHECK_FALSE(is_valid(d));
    d.ramp = {{.height = 0.0, .scale = 1.0}, {.height = 10.0, .scale = 0.5}};
    CHECK_FALSE(is_valid(d));
    // Volume noise moves no ground, so it keeps nothing in order.
    d.anchor = Anchor::Volume;
    d.ramp = {{.height = 0.0, .scale = 0.5}, {.height = 10.0, .scale = 1.0}};
    CHECK(is_valid(d));
    d = hills();
    d.ramp = {{.height = 10.0, .scale = 0.5}, {.height = 0.0, .scale = 1.0}};
    CHECK_FALSE(is_valid(d));
    d.ramp = {{.height = 0.0, .scale = 0.5}, {.height = 0.0, .scale = 1.0}};
    CHECK_FALSE(is_valid(d));
    d.ramp = {{.height = 0.0, .scale = 1.5}};
    CHECK_FALSE(is_valid(d));
    d.ramp = {{.height = 0.0, .scale = -0.5}};
    CHECK_FALSE(is_valid(d));
    d.ramp = {{.height = nan, .scale = 0.5}};
    CHECK_FALSE(is_valid(d));
    d.ramp.clear();
    for (std::size_t i = 0; i <= max_ramp_stops; ++i) {
        d.ramp.push_back({.height = static_cast<double>(i), .scale = 1.0});
    }
    CHECK_FALSE(is_valid(d));
    CHECK_FALSE(is_valid(Paint{.shape = Sphere{}, .material = ws::terrain::material_none}));
    CHECK(is_valid(plateau()));
    Uplift u = plateau();
    u.loop = nullptr;
    CHECK_FALSE(is_valid(u));
    u = plateau();
    u.band = 0.0;
    CHECK_FALSE(is_valid(u));
    u = plateau();
    u.height = nan;
    CHECK_FALSE(is_valid(u));
    // Higher than half its band, the fade could overturn the ground.
    CHECK(is_valid(plateau(-40.0)));
    CHECK_FALSE(is_valid(plateau(40.5)));
    u = plateau();
    u.warp = wander();
    CHECK(is_valid(u));
    u.warp.amplitude = -1.0;
    CHECK_FALSE(is_valid(u));
    u.warp = wander();
    u.warp.wavelength = 0.0;
    CHECK_FALSE(is_valid(u));
    u.warp = wander();
    u.warp.octaves = 33;
    CHECK_FALSE(is_valid(u));
    CHECK(reach(plateau(-45.0)) == 45.0);

    const ShapeOp cut{.shape = Sphere{.centre = {.x = 10, .y = 0, .z = 0}, .radius = 2.0},
                      .combine = Combine::Subtract,
                      .blend = 1.0};
    CHECK(influence(cut) == Box{.min = {.x = 6.75, .y = -3.25, .z = -3.25},
                                .max = {.x = 13.25, .y = 3.25, .z = 3.25}});
    CHECK(influence(Operation{hills()}).is_everywhere());
    CHECK(influence(ShapeOp{.shape = Sphere{}, .combine = Combine::Intersect}).is_everywhere());

    // A loop around the top acts in a shell cut to its cap: within 0.12 rad of the pole and 160 m
    // of the radius.
    const Box top = influence(plateau());
    CHECK(top.max.z == Approx(radius + 160.0));
    CHECK(top.min.z == Approx((radius - 160.0) * ws::dmath::cos(0.12)));
    CHECK(top.max.x == Approx((radius + 160.0) * ws::dmath::sin(0.12)));
    CHECK(top.min.x == Approx(-top.max.x));
    // Clockwise, the loop raises all but the cap: the whole shell.
    Uplift around = plateau();
    std::vector<SurfaceLoop::Vertex> v(around.loop->vertices().rbegin(),
                                       around.loop->vertices().rend());
    around.loop = std::make_shared<const SurfaceLoop>(SurfaceLoop::create(std::move(v)).value());
    constexpr double outer = radius + 160.0;
    const Box shell{.min = {.x = -outer, .y = -outer, .z = -outer},
                    .max = {.x = outer, .y = outer, .z = outer}};
    CHECK(influence(around) == shell);

    CHECK(is_valid(topsoil()));
    CHECK(is_valid(topsoil(nullptr)));
    SurfacePaint coat = topsoil();
    coat.material = ws::terrain::material_none;
    CHECK_FALSE(is_valid(coat));
    coat = topsoil();
    coat.depth = -1.0;
    CHECK_FALSE(is_valid(coat));
    coat = topsoil();
    coat.octaves = 0;
    CHECK_FALSE(is_valid(coat));
    CHECK(reach(topsoil()) == 0.0);
    // Paint acts within its band, a single band, out to its widest fraying.
    const Box coated = influence(topsoil());
    CHECK(coated.max.z == Approx(radius + 100.0));
    CHECK(coated.max.x == Approx((radius + 100.0) * ws::dmath::sin(0.12)));
    const double whole = radius + 100.0;
    CHECK(influence(topsoil(nullptr)) == Box{.min = {.x = -whole, .y = -whole, .z = -whole},
                                             .max = {.x = whole, .y = whole, .z = whole}});

    CHECK(is_valid(gorge()));
    CHECK(reach(gorge()) == 0.0);
    // Valleys need a section per vertex, floors inside their width, and beds below their top.
    Valley short_sections = gorge();
    short_sections.sections = std::make_shared<const std::vector<ValleySection>>(
        short_sections.sections->begin(), short_sections.sections->end() - 1);
    CHECK_FALSE(is_valid(short_sections));
    CHECK_FALSE(is_valid(gorge({.floor = 30.0})));
    CHECK_FALSE(is_valid(gorge({.rise = -1.0})));
    CHECK_FALSE(is_valid(gorge({.top_radius = 985.0})));
    Valley no_course = gorge();
    no_course.course = nullptr;
    CHECK_FALSE(is_valid(no_course));
    // A valley acts from its lowest bed to its top, within its width of the course.
    const Box valley_box = influence(gorge());
    CHECK(valley_box.max.z == Approx(1050.0));
    CHECK(valley_box.min.z > 900.0);
    CHECK(valley_box.max.x == Approx(1050.0 * ws::dmath::sin(0.12 + 0.03)).margin(1.0));
}

TEST_CASE("hollows are checked and know their reach", "[model][operation]") {
    constexpr double nan = std::numeric_limits<double>::quiet_NaN();
    CHECK(is_valid(pond()));
    CHECK(reach(pond()) == 3.0);
    // Hollows need a section per vertex, floors inside their width, no negative depth, and a
    // band.
    Hollow short_hollow = pond();
    short_hollow.sections = std::make_shared<const std::vector<HollowSection>>(
        short_hollow.sections->begin(), short_hollow.sections->end() - 1);
    CHECK_FALSE(is_valid(short_hollow));
    CHECK_FALSE(is_valid(pond({.floor = 20.0})));
    CHECK_FALSE(is_valid(pond({.depth = -1.0})));
    CHECK_FALSE(is_valid(pond({.depth = nan})));
    CHECK_FALSE(is_valid(pond({.band = 0.0})));
    Hollow no_hollow_course = pond();
    no_hollow_course.course = nullptr;
    CHECK_FALSE(is_valid(no_hollow_course));
    // A hollow acts within its band, within its width of the course.
    const Box hollow_box = influence(pond());
    CHECK(hollow_box.max.z == Approx(1100.0));
    CHECK(hollow_box.min.z > 850.0);
    CHECK(hollow_box.max.y > 1100.0 * ws::dmath::sin(0.1));
    CHECK(hollow_box.max.y < 0.5 * 1100.0);
}

namespace {

// One of each kind of operation acting about `centre`, `r` metres across, blended over `blend`,
// chosen by `i`.
Operation sample_op(int i, const Vec3& centre, double r, double blend) {
    const double cz = centre.z;
    const auto combine = (i % 2 == 0) ? Combine::Add : Combine::Subtract;
    const auto loop = test::ring(centre, r / radius, 5 + (i % 7), blend + 1.0);
    Operation op = ShapeOp{.shape = Sphere{.centre = centre, .radius = r},
                           .combine = combine,
                           .blend = blend,
                           .material = soil};
    if (i % 5 == 4) {
        op = SurfacePaint{.loop = loop,
                          .material = ore,
                          .depth = r,
                          .reference_radius = radius,
                          .band = 2.0 * r,
                          .seed = 4,
                          .wavelength = 3.0,
                          .octaves = 4};
    } else if (i % 11 == 10) {
        op = test::hollow({centre + Vec3{.x = -r, .y = r}, centre, centre + Vec3{.x = r}},
                          {.width = blend + 1.0,
                           .floor = 0.5 * blend,
                           .depth = r,
                           .reference_radius = radius,
                           .band = 2.0 * r});
    } else if (i % 7 == 6) {
        op = test::valley({centre + Vec3{.x = -r, .y = r}, centre, centre + Vec3{.x = r}},
                          {.width = blend + 1.0,
                           .floor = 0.5 * blend,
                           .rise = r,
                           .bed_from = cz - r,
                           .bed_to = cz - (2.0 * r),
                           .top_radius = cz + r});
    } else if (i % 3 == 2) {
        op = Uplift{.loop = loop,
                    .height = (i % 2 == 0) ? r : -r,
                    .reference_radius = radius,
                    .band = 2.0 * r,
                    .warp = i % 4 == 2 ? wander() : Warp{}};
    }
    return op;
}

} // namespace

TEST_CASE("outside its influence an operation changes only far distances", "[model][operation]") {
    ws::dmath::Rng rng{55};
    for (int i = 0; i < 100; ++i) {
        const double cx = rng.uniform(-50.0, 50.0);
        const double cy = rng.uniform(-50.0, 50.0);
        const double cz = rng.uniform(950.0, 1050.0);
        const double r = rng.uniform(1.0, 30.0);
        const double blend = rng.uniform(0.0, 20.0);
        const Operation op = sample_op(i, Vec3{.x = cx, .y = cy, .z = cz}, r, blend);
        const Box reach = influence(op);
        const std::vector<Operation> before{planet(), hills()};
        const std::vector<Operation> after{planet(), hills(), op};
        for (int j = 0; j < 200; ++j) {
            const double x = rng.uniform(-150.0, 150.0);
            const double y = rng.uniform(-150.0, 150.0);
            const double z = rng.uniform(850.0, 1150.0);
            const Vec3 p{.x = x, .y = y, .z = z};
            const double away = distance_to(reach, p);
            if (away <= 0.0) {
                continue;
            }
            const FieldSample a = evaluate(before, p, 0.0);
            const FieldSample b = evaluate(after, p, 0.0);
            REQUIRE((a.distance <= 0.0) == (b.distance <= 0.0));
            if (a.distance <= 0.0) {
                REQUIRE(a.material == b.material);
            }
            if (a.distance != b.distance || a.material != b.material) {
                REQUIRE(std::abs(a.distance) >= away);
                REQUIRE(std::abs(b.distance) >= away);
            }
        }
    }
}

TEST_CASE("evaluation is deterministic", "[model][evaluate][determinism]") {
    const std::vector<Operation> ops{planet(), hills()};
    std::uint64_t h = 0xcbf29ce484222325ULL;
    for (int i = 0; i < 64; ++i) {
        const Vec3 p = at_radius(
            {.x = ws::dmath::sin(i * 1.7), .y = ws::dmath::cos(i * 0.3), .z = 0.5}, radius + i);
        const FieldSample s = evaluate(ops, p, static_cast<double>(i % 4));
        h = (h ^ std::bit_cast<std::uint64_t>(s.distance)) * 0x100000001b3ULL;
    }
    INFO("hash " << std::to_string(h));
    CHECK(h == 0x903162ac4c702885ULL);
}
