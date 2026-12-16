#include <ws/geodesic/lattice.hpp>

#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <ranges>
#include <set>
#include <tuple>
#include <utility>
#include <vector>

using ws::dmath::Vec3;
using ws::geodesic::Lattice;
using ws::testing::unwrap;

namespace {

double angle_between(const Vec3& a, const Vec3& b) {
    return ws::dmath::atan2(ws::dmath::length(ws::dmath::cross(a, b)), ws::dmath::dot(a, b));
}

// Every triangle of the lattice, face by face.
std::vector<Lattice::Triangle> all_triangles(const Lattice& lattice) {
    std::vector<Lattice::Triangle> out;
    const std::uint32_t n = lattice.frequency();
    for (std::uint8_t f = 0; f < 20; ++f) {
        for (std::uint32_t i = 0; i < n; ++i) {
            for (std::uint32_t j = 0; i + j < n; ++j) {
                out.push_back({.face = f, .down = false, .i = i, .j = j});
                if (i + j + 1 < n) {
                    out.push_back({.face = f, .down = true, .i = i, .j = j});
                }
            }
        }
    }
    return out;
}

bool holds(const Lattice& lattice, const Lattice::Triangle& t, const Vec3& p) {
    const auto c = lattice.corners(t);
    const Vec3 a = Lattice::direction(c[0]);
    const Vec3 b = Lattice::direction(c[1]);
    const Vec3 d = Lattice::direction(c[2]);
    return ws::dmath::triple(a, b, p) >= 0.0 && ws::dmath::triple(b, d, p) >= 0.0 &&
           ws::dmath::triple(d, a, p) >= 0.0;
}

// Uniform over lo..hi inclusive.
std::uint32_t pick(ws::dmath::Rng& rng, std::uint32_t lo, std::uint32_t hi) {
    const double u = rng.uniform(0.0, static_cast<double>(hi - lo + 1));
    return lo + std::min(static_cast<std::uint32_t>(u), hi - lo);
}

Vec3 random_direction(ws::dmath::Rng& rng) {
    return ws::dmath::normalized(Vec3{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()});
}

} // namespace

TEST_CASE("lattice levels are bounded", "[geodesic][lattice]") {
    CHECK_FALSE(Lattice::create(-1));
    CHECK_FALSE(Lattice::create(Lattice::max_level + 1));
    CHECK(unwrap(Lattice::create(0)).frequency() == 1);
    CHECK(unwrap(Lattice::create(Lattice::max_level)).frequency() == (1U << 30U));
}

TEST_CASE("the lattice closes into a sphere with one name per vertex", "[geodesic][lattice]") {
    for (const int level : {0, 1, 3}) {
        const Lattice lattice = unwrap(Lattice::create(level));
        const auto triangles = all_triangles(lattice);
        const std::uint64_t n = lattice.frequency();
        REQUIRE(triangles.size() == 20 * n * n);
        std::map<Lattice::Vertex, Vec3> names;
        std::map<std::pair<Lattice::Vertex, Lattice::Vertex>, int> edges;
        for (const auto& t : triangles) {
            const auto c = lattice.corners(t);
            const Vec3 a = Lattice::direction(c[0]);
            const Vec3 b = Lattice::direction(c[1]);
            const Vec3 d = Lattice::direction(c[2]);
            // Counter-clockwise seen from outside.
            REQUIRE(ws::dmath::triple(a, b, d) > 0.0);
            for (std::size_t k = 0; k < 3; ++k) {
                const auto& from = c.at(k);
                const auto& to = c.at((k + 1) % 3);
                names.emplace(from, Lattice::direction(from));
                // Each edge once each way: the surface is closed and consistently wound.
                REQUIRE(++edges[{from, to}] == 1);
            }
        }
        for (const auto& [edge, count] : edges) {
            REQUIRE(edges.contains({edge.second, edge.first}));
        }
        CHECK(names.size() == (10 * n * n) + 2);
        // Distinct names are distinct places.
        std::set<std::tuple<double, double, double>> places;
        for (const auto& [v, d] : names) {
            places.insert({d.x, d.y, d.z});
        }
        CHECK(places.size() == names.size());
    }
}

TEST_CASE("a vertex shared by faces is named and placed the same from each",
          "[geodesic][lattice]") {
    // Along face edges and at corners at the finest level: the triangles around each vertex,
    // from every face it lies on, name their corner there exactly as it was named.
    const Lattice lattice = unwrap(Lattice::create(Lattice::max_level));
    const std::uint32_t n = lattice.frequency();
    std::set<Lattice::Vertex> shared;
    for (std::uint8_t f = 0; f < 20; ++f) {
        for (const std::uint32_t k : {1U, 12345U, n / 3, n - 1}) {
            shared.insert(lattice.vertex(f, k, 0));
            shared.insert(lattice.vertex(f, 0, k));
            shared.insert(lattice.vertex(f, k, n - k));
        }
        shared.insert(lattice.vertex(f, 0, 0));
    }
    for (const auto& v : shared) {
        const bool corner = v.corners[1] == Lattice::no_corner;
        const auto around = lattice.around(v);
        std::set<std::uint8_t> faces;
        for (const auto& t : around) {
            faces.insert(t.face);
            REQUIRE(std::ranges::contains(lattice.corners(t), v));
        }
        REQUIRE(faces.size() == (corner ? 5U : 2U));
        REQUIRE(around.size() == (corner ? 5U : 6U));
    }
}

TEST_CASE("coarser vertices are finer ones at the same direction", "[geodesic][lattice]") {
    const Lattice coarse = unwrap(Lattice::create(5));
    const Lattice fine = unwrap(Lattice::create(6));
    ws::dmath::Rng rng{7};
    for (int k = 0; k < 500; ++k) {
        const auto f = static_cast<std::uint8_t>(pick(rng, 0, 19));
        const auto i = pick(rng, 0, 32);
        const auto j = pick(rng, 0, 32 - i);
        const Lattice::Vertex a = coarse.vertex(f, i, j);
        const Lattice::Vertex b = fine.vertex(f, 2 * i, 2 * j);
        REQUIRE(a.corners == b.corners);
        REQUIRE(Lattice::direction(a) == Lattice::direction(b));
    }
}

TEST_CASE("no edge is longer than the lattice says", "[geodesic][lattice]") {
    for (const int level : {0, 2, 4}) {
        const Lattice lattice = unwrap(Lattice::create(level));
        double longest = 0.0;
        for (const auto& t : all_triangles(lattice)) {
            const auto c = lattice.corners(t);
            for (std::size_t k = 0; k < 3; ++k) {
                longest = std::max(longest, angle_between(Lattice::direction(c.at(k)),
                                                          Lattice::direction(c.at((k + 1) % 3))));
            }
        }
        CHECK(longest <= lattice.longest_edge());
        // And the bound is not loose by much.
        CHECK(longest > 0.6 * lattice.longest_edge());
    }
    for (const double angle : {1.0, 0.01, 1.0e-6, 2.0e-8}) {
        const int level = Lattice::level_for(angle);
        CHECK(unwrap(Lattice::create(level)).longest_edge() <= angle);
        CHECK(unwrap(Lattice::create(level - 1)).longest_edge() > angle);
    }
    CHECK(Lattice::level_for(10.0) == 0);
    CHECK(Lattice::level_for(0.0) == Lattice::max_level);
}

TEST_CASE("the triangles meeting a cap cover it", "[geodesic][lattice]") {
    const Lattice lattice = unwrap(Lattice::create(4));
    const auto every = all_triangles(lattice);
    ws::dmath::Rng rng{11};
    for (int trial = 0; trial < 20; ++trial) {
        const Vec3 axis = random_direction(rng);
        const double angle = rng.uniform(0.0, 0.3);
        const auto found = lattice.meeting(axis, angle);
        const std::set<Lattice::Triangle> chosen(found.begin(), found.end());
        REQUIRE(chosen.size() == found.size());
        // Every triangle with a corner in the cap, or holding its axis, is among them.
        for (const auto& t : every) {
            const auto c = lattice.corners(t);
            const bool reaches =
                holds(lattice, t, axis) || std::ranges::any_of(c, [&](const auto& v) {
                    return angle_between(axis, Lattice::direction(v)) <= angle;
                });
            if (reaches) {
                REQUIRE(chosen.contains(t));
            }
        }
        // Every direction in the cap lies in one of them.
        for (int k = 0; k < 200; ++k) {
            const Vec3 p = random_direction(rng);
            if (angle_between(axis, p) <= angle) {
                REQUIRE(std::ranges::any_of(found,
                                            [&](const auto& t) { return holds(lattice, t, p); }));
            }
        }
        // Few beyond: none more than a triangle's width outside.
        for (const auto& t : found) {
            const auto c = lattice.corners(t);
            const double nearest =
                std::ranges::min(c | std::views::transform([&](const auto& v) {
                                     return angle_between(axis, Lattice::direction(v));
                                 }));
            REQUIRE(nearest <= angle + (2.0 * lattice.longest_edge()));
        }
    }
}

TEST_CASE("a cap at the finest level holds only the triangles near it", "[geodesic][lattice]") {
    const Lattice lattice = unwrap(Lattice::create(Lattice::max_level));
    const Vec3 axis = ws::dmath::normalized(Vec3{.x = 0.3, .y = -0.5, .z = 0.8});
    const auto found = lattice.meeting(axis, 4.0 * lattice.longest_edge());
    CHECK(found.size() > 20);
    CHECK(found.size() < 400);
    CHECK(std::ranges::any_of(found, [&](const auto& t) { return holds(lattice, t, axis); }));
}

TEST_CASE("the triangles around a vertex are those with a corner there", "[geodesic][lattice]") {
    const Lattice lattice = unwrap(Lattice::create(2));
    const auto every = all_triangles(lattice);
    std::set<Lattice::Vertex> vertices;
    for (const auto& t : every) {
        for (const auto& v : lattice.corners(t)) {
            vertices.insert(v);
        }
    }
    for (const auto& v : vertices) {
        const auto found = lattice.around(v);
        const std::set<Lattice::Triangle> chosen(found.begin(), found.end());
        REQUIRE(chosen.size() == found.size());
        std::size_t expected = 0;
        for (const auto& t : every) {
            if (std::ranges::contains(lattice.corners(t), v)) {
                ++expected;
                REQUIRE(chosen.contains(t));
            }
        }
        REQUIRE(found.size() == expected);
        REQUIRE(expected == (v.corners[1] == Lattice::no_corner ? 5U : 6U));
    }
}
