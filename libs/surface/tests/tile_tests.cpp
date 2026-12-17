#include <ws/surface/tile.hpp>

#include <ws/dmath/math.hpp>
#include <ws/mesh/triangle_mesh.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <numbers>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

using namespace ws::surface;
using namespace ws::model;
using ws::geodesic::Lattice;
using ws::testing::unwrap;

namespace {

constexpr ws::mesh::MaterialId rock = 1;
constexpr double radius = 1000.0;
constexpr Interval ground_range{.lo = radius - 100.0, .hi = radius + 100.0};

Operation planet() {
    return ShapeOp{
        .shape = Sphere{.centre = {}, .radius = radius}, .combine = Combine::Add, .material = rock};
}

Operation hills() {
    return Displace{.seed = 5,
                    .anchor = Anchor::Surface,
                    .pattern = Pattern::Rolling,
                    .amplitude = 6.0,
                    .wavelength = 60.0,
                    .octaves = 5,
                    .gain = 0.5,
                    .reference_radius = radius};
}

Evaluator whole_planet(const std::vector<Operation>& ops) {
    return {ops, Sector{.axis = {.z = 1.0}, .cone = std::numbers::pi, .radii = ground_range}, 1.0};
}

std::vector<TileKey> tiles_at(int level) {
    std::vector<TileKey> out;
    out.reserve(20);
    for (std::uint8_t f = 0; f < 20; ++f) {
        out.push_back(root_tile(f));
    }
    for (int l = 0; l < level; ++l) {
        std::vector<TileKey> next;
        for (const TileKey& k : out) {
            const auto c = children(k);
            next.insert(next.end(), c.begin(), c.end());
        }
        out = std::move(next);
    }
    return out;
}

using Point = std::tuple<double, double, double>;
using Edge = std::pair<Point, Point>;

Point point(const ws::dmath::Vec3& v) {
    return {v.x, v.y, v.z};
}

// The edges used by one facet only, as they run around it.
std::set<Edge> open_edges(const ws::mesh::TriangleMesh& m) {
    std::map<Edge, int> uses;
    for (const auto& t : m.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            const Point a = point(m.positions.at(t.corners.at(k)));
            const Point b = point(m.positions.at(t.corners.at((k + 1) % 3)));
            ++uses[{a, b}];
            ++uses[{b, a}];
        }
    }
    std::set<Edge> out;
    for (const auto& t : m.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            const Edge e{point(m.positions.at(t.corners.at(k))),
                         point(m.positions.at(t.corners.at((k + 1) % 3)))};
            if (uses.at(e) == 1) {
                out.insert(e);
            }
        }
    }
    return out;
}

// How many of `a`'s open edges `b` runs along the other way.
std::size_t meeting(const std::set<Edge>& a, const std::set<Edge>& b) {
    return static_cast<std::size_t>(
        std::ranges::count_if(a, [&](const Edge& e) { return b.contains({e.second, e.first}); }));
}

// Tiles across face edges, at face corners and inside faces.
std::vector<TileKey> sample_tiles(int level) {
    const std::vector<TileKey> all = tiles_at(level);
    std::vector<TileKey> out;
    for (std::size_t k = 0; k < all.size(); k += 37) {
        out.push_back(all.at(k));
    }
    return out;
}

} // namespace

TEST_CASE("tiles split into four and back", "[surface][tile]") {
    for (int level = 1; level <= 3; ++level) {
        const std::vector<TileKey> all = tiles_at(level);
        const std::set<TileKey> unique(all.begin(), all.end());
        REQUIRE(unique.size() == 20U << (2U * static_cast<unsigned>(level)));
        for (const TileKey& k : all) {
            REQUIRE(k.level == level);
            for (const TileKey& c : children(k)) {
                REQUIRE(parent(c) == k);
            }
        }
    }
}

TEST_CASE("a tile's children lie inside it", "[surface][tile]") {
    for (const TileKey& k : sample_tiles(2)) {
        const auto c = corners(k);
        std::set<Lattice::Vertex> inside;
        for (const TileKey& child : children(k)) {
            for (const Lattice::Vertex& v : corners(child)) {
                inside.insert(v);
            }
        }
        // The parent's corners and the middles of its sides, named at the finer level.
        REQUIRE(inside.size() == 6);
        for (const Lattice::Vertex& v : c) {
            const auto d = Lattice::direction(v);
            REQUIRE(std::ranges::any_of(
                inside, [&](const Lattice::Vertex& w) { return Lattice::direction(w) == d; }));
        }
    }
}

TEST_CASE("a tile shares each side with its neighbour there", "[surface][tile]") {
    for (const TileKey& k : sample_tiles(3)) {
        const auto c = corners(k);
        const auto across = neighbours(k);
        for (std::size_t s = 0; s < 3; ++s) {
            const TileKey& n = across.at(s);
            REQUIRE(n.level == k.level);
            REQUIRE(n != k);
            const auto nc = corners(n);
            REQUIRE(std::ranges::find(nc, c.at(s)) != nc.end());
            REQUIRE(std::ranges::find(nc, c.at((s + 1) % 3)) != nc.end());
            const auto back = neighbours(n);
            REQUIRE(std::ranges::find(back, k) != back.end());
        }
    }
}

TEST_CASE("a tile's vertices stand on the ground", "[surface][tile]") {
    const std::vector<Operation> ops{planet(), hills()};
    const Evaluator field = whole_planet(ops);
    const TileKey key = sample_tiles(4).at(3);
    for (const std::array<bool, 3> finer :
         {std::array{false, false, false}, std::array{true, false, false},
          std::array{true, true, false}, std::array{true, true, true}}) {
        const TileGround t =
            unwrap(ground_on_tile(field, key, {.steps_log2 = 3, .finer_sides = finer}, 9));
        REQUIRE(ws::mesh::validate(t.ground).has_value());
        const auto split = static_cast<std::size_t>(std::ranges::count(finer, true));
        REQUIRE(t.ground.triangles.size() == 64 + (8 * split));
        for (const auto& p : t.ground.positions) {
            const double r = ws::dmath::length(p);
            const auto g = unwrap(field.surface(p / r, 0.25));
            REQUIRE(std::abs(r - g.radius) < 1.0e-9);
        }
        for (const auto& tri : t.ground.triangles) {
            const auto& a = t.ground.positions.at(tri.corners[0]);
            const auto& b = t.ground.positions.at(tri.corners[1]);
            const auto& c = t.ground.positions.at(tri.corners[2]);
            REQUIRE(ws::dmath::dot(ws::dmath::cross(b - a, c - a), a) > 0.0);
            REQUIRE(tri.material == rock);
        }
    }
}

TEST_CASE("neighbouring tiles meet along their sides exactly", "[surface][tile]") {
    const std::vector<Operation> ops{planet(), hills()};
    const Evaluator field = whole_planet(ops);
    constexpr int steps_log2 = 2;
    constexpr std::size_t steps = 4;
    for (const TileKey& k : sample_tiles(3)) {
        const auto across = neighbours(k);
        for (std::size_t s = 0; s < 3; ++s) {
            const TileKey& n = across.at(s);
            // Both at one level.
            const TileGround here = unwrap(ground_on_tile(field, k, {.steps_log2 = steps_log2}, 9));
            const TileGround there =
                unwrap(ground_on_tile(field, n, {.steps_log2 = steps_log2}, 9));
            REQUIRE(meeting(open_edges(here.ground), open_edges(there.ground)) == steps);

            // The neighbour split a level finer.
            std::array<bool, 3> finer{};
            finer.at(s) = true;
            const TileGround coarse = unwrap(
                ground_on_tile(field, k, {.steps_log2 = steps_log2, .finer_sides = finer}, 9));
            const std::set<Edge> coarse_open = open_edges(coarse.ground);
            std::set<Edge> fine_open;
            for (const TileKey& c : children(n)) {
                const auto e = open_edges(
                    unwrap(ground_on_tile(field, c, {.steps_log2 = steps_log2}, 9)).ground);
                fine_open.insert(e.begin(), e.end());
            }
            REQUIRE(meeting(coarse_open, fine_open) == 2 * steps);
            REQUIRE(meeting(fine_open, coarse_open) == 2 * steps);
        }
    }
}

TEST_CASE("a tile's children fit where it lay", "[surface][tile]") {
    const std::vector<Operation> ops{planet(), hills()};
    const Evaluator field = whole_planet(ops);
    for (const TileKey& k : sample_tiles(3)) {
        const TileGround whole = unwrap(
            ground_on_tile(field, k, {.steps_log2 = 2, .finer_sides = {true, true, true}}, 9));
        std::vector<std::set<Edge>> parts;
        for (const TileKey& c : children(k)) {
            parts.push_back(
                open_edges(unwrap(ground_on_tile(field, c, {.steps_log2 = 2}, 9)).ground));
        }
        // The children's edges not met by another child run around the outside.
        std::set<Edge> outside;
        for (std::size_t a = 0; a < parts.size(); ++a) {
            for (const Edge& e : parts.at(a)) {
                bool met = false;
                for (std::size_t b = 0; b < parts.size(); ++b) {
                    met = met || (b != a && parts.at(b).contains({e.second, e.first}));
                }
                if (!met) {
                    outside.insert(e);
                }
            }
        }
        REQUIRE(outside == open_edges(whole.ground));
    }
}

TEST_CASE("a tile's error is the ground it leaves out", "[surface][tile]") {
    const TileKey key = sample_tiles(3).at(2);
    SECTION("nothing at full detail") {
        const std::vector<Operation> ops{planet(), hills()};
        const TileGround t = unwrap(ground_on_tile(whole_planet(ops), key, {.steps_log2 = 6}, 9));
        REQUIRE(t.error == 0.0);
    }
    SECTION("the sag of its facets beneath a smooth sphere") {
        const std::vector<Operation> ops{planet()};
        const TileGround t = unwrap(ground_on_tile(whole_planet(ops), key, {.steps_log2 = 2}, 9));
        const double edge = unwrap(Lattice::create(key.level + 2)).longest_edge();
        REQUIRE(t.error > 0.0);
        REQUIRE(t.error <= radius * (1.0 - std::cos(edge / 2.0)) * (1.0 + 1.0e-6));
    }
    SECTION("less where the tile is made finer") {
        const std::vector<Operation> ops{planet(), hills()};
        const Evaluator field = whole_planet(ops);
        const double coarse = unwrap(ground_on_tile(field, key, {.steps_log2 = 2}, 9)).error;
        const double fine = unwrap(ground_on_tile(field, key, {.steps_log2 = 4}, 9)).error;
        REQUIRE(fine > 0.0);
        REQUIRE(fine < coarse);
    }
}

TEST_CASE("a tile is made no finer than full detail", "[surface][tile]") {
    const std::vector<Operation> ops{planet()};
    const Evaluator field = whole_planet(ops);
    const TileKey key = sample_tiles(3).at(0);
    REQUIRE_FALSE(ground_on_tile(field, key, {.steps_log2 = 7}, 9).has_value());
    REQUIRE_FALSE(
        ground_on_tile(field, key, {.steps_log2 = 6, .finer_sides = {false, true, false}}, 9)
            .has_value());
    REQUIRE(ground_on_tile(field, key, {.steps_log2 = 6}, 9).has_value());
}
