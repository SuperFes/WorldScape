#include <ws/geodesic/grid.hpp>

#include <ws/dmath/hash.hpp>
#include <ws/dmath/random.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <string>

using namespace ws::geodesic;
using ws::dmath::Vec3;
using ws::testing::unwrap;

namespace {

Vec3 random_direction(ws::dmath::Rng& rng) {
    for (;;) {
        const double x = rng.uniform(-1.0, 1.0);
        const double y = rng.uniform(-1.0, 1.0);
        const double z = rng.uniform(-1.0, 1.0);
        const Vec3 v{.x = x, .y = y, .z = z};
        const double len2 = ws::dmath::dot(v, v);
        if (len2 > 1e-6 && len2 <= 1.0) {
            return v;
        }
    }
}

CellId brute_nearest(const Grid& grid, const Vec3& d) {
    CellId best = 0;
    double best_dot = ws::dmath::dot(grid.centre(0), d);
    for (CellId c = 1; c < grid.cell_count(); ++c) {
        const double v = ws::dmath::dot(grid.centre(c), d);
        if (v > best_dot) {
            best = c;
            best_dot = v;
        }
    }
    return best;
}

} // namespace

TEST_CASE("grid frequency is validated", "[geodesic]") {
    CHECK_FALSE(Grid::create(0));
    CHECK_FALSE(Grid::create(-3));
    CHECK_FALSE(Grid::create(Grid::max_frequency + 1));
    CHECK(Grid::create(1));
}

TEST_CASE("frequency is chosen from a cell count", "[geodesic]") {
    CHECK(Grid::frequency_for_cells(0) == 1);
    CHECK(Grid::frequency_for_cells(12) == 1);
    CHECK(Grid::frequency_for_cells(42) == 2);
    CHECK(Grid::frequency_for_cells(40'962) == 64);
    CHECK(Grid::frequency_for_cells(40'000) == 63);
    CHECK(Grid::frequency_for_cells(41'000) == 64);
    CHECK(Grid::frequency_for_cells(UINT64_MAX) == Grid::max_frequency);
}

TEST_CASE("grid has the geodesic counts and shapes", "[geodesic]") {
    const int n = GENERATE(1, 2, 3, 5, 16);
    const Grid grid = unwrap(Grid::create(n));
    const auto un = static_cast<std::size_t>(n);
    CHECK(grid.cell_count() == (10 * un * un) + 2);
    CHECK(grid.triangle_count() == 20 * un * un);
    int pentagons = 0;
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        const auto degree = grid.neighbours(c).size();
        REQUIRE((degree == 5 || degree == 6));
        pentagons += degree == 5 ? 1 : 0;
        CHECK(std::fabs(ws::dmath::length(grid.centre(c)) - 1.0) < 1e-15);
    }
    CHECK(pentagons == 12);
}

TEST_CASE("cell areas cover the sphere evenly", "[geodesic]") {
    const Grid grid = unwrap(Grid::create(32));
    double total = 0.0;
    double smallest = 1e9;
    double largest = 0.0;
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        total += grid.area(c);
        smallest = std::min(smallest, grid.area(c));
        largest = std::max(largest, grid.area(c));
    }
    CHECK(std::fabs(total - (4.0 * std::numbers::pi)) < 1e-11);
    // Projecting flat faces crowds cells toward the icosahedron's corners; pentagons are smaller
    // still. The spread converges to about 2.4 as the frequency grows.
    INFO("largest / smallest cell area: " << largest / smallest);
    CHECK(largest / smallest < 2.4);
}

TEST_CASE("neighbour rings are symmetric and counter-clockwise", "[geodesic]") {
    const Grid grid = unwrap(Grid::create(7));
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        const auto ring = grid.neighbours(c);
        for (std::size_t k = 0; k < ring.size(); ++k) {
            const CellId x = ring[k];
            const CellId y = ring[(k + 1) % ring.size()];
            const auto back = grid.neighbours(x);
            CHECK(std::ranges::find(back, c) != back.end());
            CHECK(ws::dmath::triple(grid.centre(c), grid.centre(x), grid.centre(y)) > 0.0);
        }
    }
}

TEST_CASE("triangles are counter-clockwise and adjacency is mutual", "[geodesic]") {
    const Grid grid = unwrap(Grid::create(6));
    for (TriangleId t = 0; t < grid.triangle_count(); ++t) {
        const auto& tc = grid.triangle(t).cells;
        CHECK(ws::dmath::triple(grid.centre(tc[0]), grid.centre(tc[1]), grid.centre(tc[2])) > 0.0);
        for (std::size_t k = 0; k < 3; ++k) {
            const TriangleId other = grid.adjacent(t)[k];
            const auto& oc = grid.triangle(other).cells;
            // The neighbour holds the same edge, reversed, and points back across it.
            bool mutual = false;
            for (std::size_t m = 0; m < 3; ++m) {
                if (oc[m] == tc[(k + 1) % 3] && oc[(m + 1) % 3] == tc[k]) {
                    mutual = grid.adjacent(other)[m] == t;
                }
            }
            CHECK(mutual);
        }
    }
}

// The nearest-cell and triangle walks are exact only on a Delaunay triangulation: no corner of a
// neighbouring triangle may lie inside a triangle's circumcircle.
TEST_CASE("the triangulation is Delaunay", "[geodesic]") {
    const int n = GENERATE(1, 2, 3, 4, 7, 16, 33, 128);
    const Grid grid = unwrap(Grid::create(n));
    double worst = -1.0;
    for (TriangleId t = 0; t < grid.triangle_count(); ++t) {
        const auto& tc = grid.triangle(t).cells;
        const Vec3& a = grid.centre(tc[0]);
        const Vec3 normal = ws::dmath::cross(grid.centre(tc[1]) - a, grid.centre(tc[2]) - a);
        for (std::size_t k = 0; k < 3; ++k) {
            const auto& oc = grid.triangle(grid.adjacent(t)[k]).cells;
            for (const CellId c : oc) {
                worst = std::max(worst, ws::dmath::dot(normal, grid.centre(c) - a));
            }
        }
    }
    // Shared corners give exactly 0; anything above would be inside a circumcircle.
    INFO("frequency " << n << ", largest circumcircle intrusion " << worst);
    CHECK(worst <= 1e-15);
}

TEST_CASE("nearest finds the closest cell centre", "[geodesic]") {
    const int n = GENERATE(1, 4, 17, 64);
    const Grid grid = unwrap(Grid::create(n));
    ws::dmath::Rng rng(static_cast<std::uint64_t>(n));
    for (int i = 0; i < 300; ++i) {
        const Vec3 d = random_direction(rng);
        CHECK(grid.nearest(d) == brute_nearest(grid, d));
        CHECK(grid.nearest(d * 1e6) == grid.nearest(d));
    }
    for (CellId c = 0; c < grid.cell_count(); c += 7) {
        CHECK(grid.nearest(grid.centre(c)) == c);
    }
}

TEST_CASE("locate finds the containing triangle and its weights", "[geodesic]") {
    const Grid grid = unwrap(Grid::create(23));
    ws::dmath::Rng rng(5);
    for (int i = 0; i < 2'000; ++i) {
        const Vec3 d = random_direction(rng);
        const Location loc = grid.locate(d);
        CHECK(loc.cells == grid.triangle(loc.triangle).cells);
        double sum = 0.0;
        Vec3 blend{};
        for (std::size_t k = 0; k < 3; ++k) {
            REQUIRE(loc.weights[k] >= 0.0);
            sum += loc.weights[k];
            blend = blend + (grid.centre(loc.cells[k]) * loc.weights[k]);
        }
        CHECK(std::fabs(sum - 1.0) < 1e-14);
        // The weights place the triangle's plane point exactly on the query's ray.
        CHECK(ws::dmath::length(ws::dmath::cross(ws::dmath::normalized(blend),
                                                 ws::dmath::normalized(d))) < 1e-14);
    }
}

TEST_CASE("interpolated fields have no seams", "[geodesic]") {
    const Grid grid = unwrap(Grid::create(11));
    const auto value = [](CellId c) { return ws::dmath::unit_double(ws::dmath::hash(3, c)); };
    const auto field = [&](const Vec3& d) {
        const Location loc = grid.locate(d);
        double v = 0.0;
        for (std::size_t k = 0; k < 3; ++k) {
            v += value(loc.cells[k]) * loc.weights[k];
        }
        return v;
    };
    // Step across every triangle edge at its midpoint.
    double worst = 0.0;
    for (TriangleId t = 0; t < grid.triangle_count(); ++t) {
        const auto& tc = grid.triangle(t).cells;
        for (std::size_t k = 0; k < 3; ++k) {
            const Vec3 mid = grid.centre(tc[k]) + grid.centre(tc[(k + 1) % 3]);
            const Vec3 normal = ws::dmath::normalized(
                ws::dmath::cross(grid.centre(tc[k]), grid.centre(tc[(k + 1) % 3])));
            const double jump =
                std::fabs(field(mid + (normal * 1e-10)) - field(mid - (normal * 1e-10)));
            worst = std::max(worst, jump);
        }
    }
    INFO("largest change across an edge: " << worst);
    CHECK(worst < 1e-8);
}

// Generated worlds depend on these exact bits.
TEST_CASE("grid geometry is pinned", "[geodesic][determinism]") {
    const Grid grid = unwrap(Grid::create(37));
    std::uint64_t h = 0xcbf29ce484222325ULL;
    const auto add = [&](double v) {
        h = (h ^ std::bit_cast<std::uint64_t>(v)) * 0x100000001b3ULL;
    };
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        add(grid.centre(c).x);
        add(grid.centre(c).y);
        add(grid.centre(c).z);
        add(grid.area(c));
    }
    ws::dmath::Rng rng(6);
    for (int i = 0; i < 2'000; ++i) {
        const Location loc = grid.locate(random_direction(rng));
        add(static_cast<double>(loc.triangle));
        add(loc.weights[0]);
        add(loc.weights[1]);
    }
    INFO("hash " << std::to_string(h));
    CHECK(h == 0x90ed76161f7fa9bfULL);
}
