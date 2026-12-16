#include <ws/model/ground.hpp>

#include "support/loops.hpp"

#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <memory>
#include <optional>
#include <vector>

using namespace ws::model;
using Catch::Approx;
using ws::testing::unwrap;

namespace {

constexpr ws::terrain::MaterialId rock = 1;
constexpr double radius = 1000.0;

std::vector<Operation> world() {
    return {ShapeOp{.shape = Sphere{.centre = {}, .radius = radius},
                    .combine = Combine::Add,
                    .material = rock},
            Uplift{.loop = test::ring({.z = 1.0}, 0.3, 9, 60.0),
                   .height = 40.0,
                   .reference_radius = radius,
                   .band = 100.0},
            Displace{.seed = 2,
                     .anchor = Anchor::Surface,
                     .pattern = Pattern::Rolling,
                     .amplitude = 15.0,
                     .wavelength = 200.0,
                     .octaves = 6,
                     .gain = 0.5,
                     .reference_radius = radius}};
}

std::vector<Vec3> scattered(int count, std::uint64_t seed) {
    ws::dmath::Rng rng{seed};
    std::vector<Vec3> out;
    out.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i) {
        out.push_back(
            ws::dmath::normalized(Vec3{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()}));
    }
    return out;
}

constexpr Interval range{.lo = radius - 100.0, .hi = radius + 100.0};

} // namespace

TEST_CASE("the ground of a sphere is its radius", "[model][ground]") {
    const std::vector<Operation> ops{world().front()};
    const auto directions = scattered(50, 1);
    for (const auto& r : ground_radii(ops, directions, range, 7.0)) {
        CHECK(unwrap(r) == Approx(radius).margin(1e-9));
    }
}

TEST_CASE("the ground is where the field turns solid", "[model][ground]") {
    const std::vector<Operation> ops = world();
    const auto directions = scattered(300, 2);
    constexpr double spacing = 5.0;
    const auto ground = ground_radii(ops, directions, range, spacing);
    for (std::size_t i = 0; i < directions.size(); ++i) {
        const double g = unwrap(ground[i]);
        const Vec3& d = directions[i];
        CHECK(evaluate(ops, d * g, spacing).distance <= 0.0);
        CHECK(evaluate(ops, d * (g + 1e-6), spacing).distance > 0.0);
        // Open all the way up from there, at the spacing it was found by.
        for (int step = 1; g + (step * spacing) <= range.hi; ++step) {
            REQUIRE(evaluate(ops, d * (g + (step * spacing)), spacing).distance > 0.0);
        }
    }
}

TEST_CASE("asking together gives what asking alone does", "[model][ground]") {
    const std::vector<Operation> ops = world();
    auto directions = scattered(200, 3);
    const auto together = ground_radii(ops, directions, range, 3.0);
    for (std::size_t i = 0; i < directions.size(); i += 17) {
        const auto alone = ground_radii(ops, std::span{&directions[i], 1}, range, 3.0);
        REQUIRE(alone[0] == together[i]);
    }
    // Order makes no difference either.
    std::ranges::reverse(directions);
    const auto reversed = ground_radii(ops, directions, range, 3.0);
    for (std::size_t i = 0; i < directions.size(); ++i) {
        REQUIRE(reversed[i] == together[directions.size() - 1 - i]);
    }
}

TEST_CASE("no ground where the range is all open or all solid", "[model][ground]") {
    const std::vector<Operation> ops = world();
    const std::vector<Vec3> up{Vec3{.z = 1.0}};
    CHECK_FALSE(ground_radii(ops, up, {.lo = radius + 200.0, .hi = radius + 300.0}, 5.0)[0]);
    CHECK_FALSE(ground_radii(ops, up, {.lo = radius - 300.0, .hi = radius - 200.0}, 5.0)[0]);
    CHECK(ground_radii(ops, std::vector<Vec3>{}, range, 5.0).empty());
}

namespace {

// Everything generation lays down, in its order: a plateau, a valley through it, hills scaled
// by height, gullies, a channel, a pond and paints.
std::vector<Operation> generated() {
    const Warp wander{.seed = 31, .amplitude = 8.0, .wavelength = 30.0, .octaves = 8};
    std::vector<Operation> ops = world();
    auto& plateau = std::get<Uplift>(ops[1]);
    plateau.warp = wander;
    auto& hills = std::get<Displace>(ops[2]);
    hills.ramp = {{.height = -20.0, .scale = 0.4}, {.height = 60.0, .scale = 1.0}};
    hills.warp = wander;
    // Taken before inserting, which moves the operations.
    const std::shared_ptr<const SurfaceLoop> plateau_loop = plateau.loop;
    const std::vector<Vec3> course{{.x = -0.3, .y = 0.05, .z = 1.0},
                                   {.x = 0.0, .y = -0.02, .z = 1.0},
                                   {.x = 0.3, .y = 0.08, .z = 1.0}};
    ops.insert(ops.begin() + 2, test::valley(course, {.width = 40.0,
                                                      .floor = 6.0,
                                                      .rise = 20.0,
                                                      .bed_from = 1010.0,
                                                      .bed_to = 1002.0,
                                                      .top_radius = 1150.0}));
    ops.emplace_back(
        Erode{.seed = 9,
              .amplitude = 4.0,
              .wavelength = 80.0,
              .octaves = 6,
              .gain = 0.5,
              .full_slope = 0.2,
              .foot_height = -20.0,
              .peak_height = 40.0,
              .reference_radius = radius,
              .ramp = {{.height = 0.0, .scale = 0.5}, {.height = 50.0, .scale = 1.0}}});
    ops.emplace_back(test::valley(course, {.width = 8.0,
                                           .floor = 2.0,
                                           .rise = 1.0,
                                           .bed_from = 1008.0,
                                           .bed_to = 1000.0,
                                           .top_radius = 1150.0}));
    ops.emplace_back(test::hollow({{.x = -0.1, .y = 0.2, .z = 1.0},
                                   {.x = 0.05, .y = 0.25, .z = 1.0},
                                   {.x = 0.15, .y = 0.2, .z = 1.0}},
                                  {.width = 25.0, .floor = 5.0, .depth = 4.0, .band = 100.0}));
    ops.emplace_back(SurfacePaint{.loop = plateau_loop,
                                  .material = 2,
                                  .depth = 2.0,
                                  .reference_radius = radius,
                                  .band = 100.0,
                                  .seed = 77,
                                  .wavelength = 10.0,
                                  .octaves = 6});
    return ops;
}

// Directions spread over a cone about `axis`.
std::vector<Vec3> within_cone(const Vec3& axis, double cone, int count, std::uint64_t seed) {
    ws::dmath::Rng rng{seed};
    std::vector<Vec3> out;
    while (out.size() < static_cast<std::size_t>(count)) {
        const Vec3 d =
            ws::dmath::normalized(Vec3{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()});
        if (angle_between(axis, d) <= cone) {
            out.push_back(d);
        }
    }
    return out;
}

constexpr double cone = 0.4;

} // namespace

TEST_CASE("the ground worked out directly is where the field turns solid", "[model][ground]") {
    const std::vector<Operation> ops = generated();
    const Vec3 pole{.z = 1.0};
    const auto directions = within_cone(pole, cone, 400, 4);
    for (const double spacing : {1.0, 4.0}) {
        const Evaluator field(ops, Sector{.axis = pole, .cone = cone, .radii = range}, spacing);
        REQUIRE(field.height_field());
        const auto searched = ground_radii(ops, directions, range, spacing);
        for (std::size_t i = 0; i < directions.size(); ++i) {
            const Vec3& d = directions[i];
            const double g = unwrap(field.ground(d));
            REQUIRE(g == Approx(unwrap(searched[i])).margin(1e-5));
            REQUIRE(field(d * (g - 1e-4)).distance <= 0.0);
            REQUIRE(field(d * (g + 1e-4)).distance > 0.0);
        }
    }
}

TEST_CASE("the ground and the field beneath it read together are what each gives alone",
          "[model][ground]") {
    const std::vector<Operation> ops = generated();
    const Vec3 pole{.z = 1.0};
    const Evaluator field(ops, Sector{.axis = pole, .cone = cone, .radii = range}, 1.0);
    std::vector<int> seen(3, 0);
    for (const Vec3& d : within_cone(pole, cone, 400, 6)) {
        for (const double depth : {0.25, 3.0}) {
            const Evaluator::GroundSample s = unwrap(field.surface(d, depth));
            const double g = unwrap(field.ground(d));
            REQUIRE(s.radius == g);
            const FieldSample beneath = field(d * (g - depth));
            REQUIRE(s.beneath.material == beneath.material);
            REQUIRE(s.beneath.distance == Approx(beneath.distance).margin(1e-9));
            ++seen.at(s.beneath.material);
        }
    }
    // Both the rock and the plateau's paint lie beneath somewhere.
    CHECK(seen.at(rock) > 0);
    CHECK(seen.at(2) > 0);
}

TEST_CASE("the ground follows a hollow sinking across the edge of its band", "[model][ground]") {
    // Hills carry the ground in and out of the hollow's band, 3 m either side of the reference:
    // sunk within it, standing where it was beyond, and held at the band's edges between.
    std::vector<Operation> ops{world().front()};
    ops.emplace_back(Displace{.seed = 2,
                              .anchor = Anchor::Surface,
                              .pattern = Pattern::Rolling,
                              .amplitude = 6.0,
                              .wavelength = 200.0,
                              .octaves = 4,
                              .gain = 0.5,
                              .reference_radius = radius});
    ops.emplace_back(test::hollow({{.x = -0.1, .z = 1.0}, {.x = 0.1, .z = 1.0}},
                                  {.width = 60.0, .floor = 20.0, .depth = 4.0, .band = 3.0}));
    const Vec3 pole{.z = 1.0};
    const auto directions = within_cone(pole, 0.15, 200, 5);
    const Evaluator field(ops, Sector{.axis = pole, .cone = 0.15, .radii = range}, 1.0);
    // Where the band's top cuts ground just above it from the hollow below, a sliver too thin
    // for a search a spacing at a time to see is still the outermost solid.
    for (const Vec3& d : directions) {
        const double g = unwrap(field.ground(d));
        REQUIRE(field(d * (g - 1e-4)).distance <= 0.0);
        // Finely just above it, then a metre at a time.
        for (int step = 0; step < 2000; ++step) {
            REQUIRE(field(d * (g + 1e-4 + (step * 0.005))).distance > 0.0);
        }
        for (int step = 10; g + step <= range.hi; ++step) {
            REQUIRE(field(d * (g + step)).distance > 0.0);
        }
    }
}

TEST_CASE("a region refined from another finds the same ground", "[model][ground]") {
    const std::vector<Operation> ops = generated();
    const Vec3 pole{.z = 1.0};
    const Evaluator field(ops, Sector{.axis = pole, .cone = cone, .radii = range}, 2.0);
    for (const Vec3& d : within_cone(pole, cone, 60, 6)) {
        const Evaluator column = field.within(Sector{.axis = d, .cone = 0.0, .radii = range});
        const double g = unwrap(field.ground(d));
        CHECK(unwrap(column.ground(d)) == g);
        CHECK(unwrap(field.ground(d)) == g);
    }
}

TEST_CASE("overlapping regions find exactly the same ground where they meet", "[model][ground]") {
    // Neighbouring patches stand on the same lattice vertices along their seam, so must agree to
    // the bit.
    const std::vector<Operation> ops = generated();
    const Vec3 pole{.z = 1.0};
    const Vec3 east = ws::dmath::normalized({.x = 0.15, .z = 1.0});
    const Evaluator a(ops, Sector{.axis = pole, .cone = 0.2, .radii = range}, 2.0);
    const Evaluator b(ops, Sector{.axis = east, .cone = 0.12, .radii = range}, 2.0);
    int shared = 0;
    for (const Vec3& d : within_cone(pole, 0.2, 400, 8)) {
        if (angle_between(east, d) <= 0.12) {
            REQUIRE(unwrap(a.ground(d)) == unwrap(b.ground(d)));
            ++shared;
        }
    }
    CHECK(shared > 50);
}

TEST_CASE("spheres about the centre combine into the ground directly", "[model][ground]") {
    const Vec3 up{.z = 1.0};
    const auto ground = [&](std::vector<Operation> ops) {
        return Evaluator(ops, Sector{.axis = up, .cone = 0.0, .radii = {.lo = 0.0, .hi = 2000.0}},
                         1.0)
            .ground(up);
    };
    const auto sphere = [](double r, Combine c) {
        return ShapeOp{.shape = Sphere{.centre = {}, .radius = r}, .combine = c, .material = rock};
    };
    CHECK(ground({sphere(radius, Combine::Add), sphere(1200.0, Combine::Add)}) == 1200.0);
    CHECK(ground({sphere(radius, Combine::Add), sphere(900.0, Combine::Intersect)}) == 900.0);
    // A hollow core leaves the ground over it; cutting everything leaves none.
    CHECK(ground({sphere(radius, Combine::Add), sphere(500.0, Combine::Subtract)}) == radius);
    CHECK_FALSE(ground({sphere(radius, Combine::Add), sphere(1100.0, Combine::Subtract)}));
    CHECK_FALSE(ground({}));
}

TEST_CASE("a sphere holding the centre off it stands as ground along every direction",
          "[model][ground]") {
    const ShapeOp tilted{.shape = Sphere{.centre = {.x = 200.0, .z = -50.0}, .radius = radius},
                         .combine = Combine::Add,
                         .material = rock};
    const std::vector<Operation> ops{tilted};
    const Evaluator field(
        ops, Sector{.axis = {.z = 1.0}, .cone = 3.0, .radii = {.lo = 0.0, .hi = 2000.0}}, 1.0);
    REQUIRE(field.height_field());
    ws::dmath::Rng rng{3};
    for (int i = 0; i < 200; ++i) {
        const Vec3 d = ws::dmath::normalized({.x = rng.uniform(-1.0, 1.0),
                                              .y = rng.uniform(-1.0, 1.0),
                                              .z = rng.uniform(-1.0, 1.0)});
        const auto g = field.ground(d);
        if (!g) {
            continue;
        }
        REQUIRE(field(d * *g).distance == Approx(0.0).margin(1e-6));
    }
}

TEST_CASE("no ground outside the region's radii", "[model][ground]") {
    const std::vector<Operation> ops = world();
    const Vec3 up{.z = 1.0};
    const auto at = [&](Interval radii) {
        return Evaluator(ops, Sector{.axis = up, .cone = 0.0, .radii = radii}, 1.0).ground(up);
    };
    CHECK(at(range));
    CHECK_FALSE(at({.lo = radius + 200.0, .hi = radius + 300.0}));
    CHECK_FALSE(at({.lo = radius - 300.0, .hi = radius - 200.0}));
}

TEST_CASE("surfaces facing any way make no height field", "[model][ground]") {
    const Vec3 up{.z = 1.0};
    const Sector region{.axis = up, .cone = 0.1, .radii = range};
    const auto with = [&](const Operation& op) {
        std::vector<Operation> ops = world();
        ops.push_back(op);
        return Evaluator(ops, region, 1.0);
    };
    const Vec3 above = up * (radius + 50.0);
    const Evaluator boulder = with(ShapeOp{.shape = Sphere{.centre = above, .radius = 20.0},
                                           .combine = Combine::Add,
                                           .material = rock});
    CHECK_FALSE(boulder.height_field());
    CHECK_FALSE(boulder.ground(up));
    CHECK_FALSE(boulder.surface(up, 1.0));
    Displace rough = std::get<Displace>(world()[2]);
    rough.anchor = Anchor::Volume;
    CHECK_FALSE(with(rough).height_field());
    // A shape acting nowhere in the region leaves its ground as it was.
    const Evaluator far = with(ShapeOp{.shape = Sphere{.centre = above * -1.0, .radius = 20.0},
                                       .combine = Combine::Add,
                                       .material = rock});
    CHECK(far.height_field());
    CHECK(far.ground(up) == Evaluator(world(), region, 1.0).ground(up));
}
