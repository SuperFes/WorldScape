#include <ws/geodesic/contours.hpp>

#include <ws/dmath/math.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <functional>
#include <numbers>
#include <vector>

using namespace ws::geodesic;
using ws::dmath::Vec3;
using ws::testing::unwrap;

namespace {

std::vector<double> field(const Grid& grid, const std::function<double(const Vec3&)>& f) {
    std::vector<double> values(grid.cell_count());
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        values[c] = f(grid.centre(c));
    }
    return values;
}

double angle(const Vec3& a, const Vec3& b) {
    return ws::dmath::atan2(ws::dmath::length(ws::dmath::cross(a, b)), ws::dmath::dot(a, b));
}

// Turning of a closed polyline on the sphere: near 2 pi less its enclosed area when it runs
// counter-clockwise around a small region, negative when it runs clockwise.
double turning(const Contour& c) {
    double sum = 0.0;
    const std::size_t n = c.size();
    for (std::size_t i = 0; i < n; ++i) {
        const Vec3& u = c[(i + n - 1) % n].direction;
        const Vec3& v = c[i].direction;
        const Vec3& w = c[(i + 1) % n].direction;
        const Vec3 in = ws::dmath::cross(ws::dmath::cross(u, v), v);
        const Vec3 out = ws::dmath::cross(ws::dmath::cross(v, w), v);
        sum +=
            ws::dmath::atan2(ws::dmath::dot(ws::dmath::cross(in, out), v), ws::dmath::dot(in, out));
    }
    return sum;
}

} // namespace

TEST_CASE("a latitude band gives one ring with the higher side on its left",
          "[geodesic][contours]") {
    const Grid grid = unwrap(Grid::create(24));
    const auto values = field(grid, [](const Vec3& p) { return p.z; });
    const auto lines = contours(grid, values, 0.5);
    REQUIRE(lines.size() == 1);
    const Contour& ring = lines.front();
    CHECK(ring.size() > 50);
    for (const ContourPoint& p : ring) {
        // On the circle z = 0.5, up to how far a chord between cells sags below the sphere.
        REQUIRE(p.direction.z == Catch::Approx(0.5).margin(5e-3));
        REQUIRE(p.slope == Catch::Approx(std::sqrt(0.75)).margin(0.05));
    }
    // Counter-clockwise around the cap above z = 0.5, whose area is pi.
    CHECK(turning(ring) == Catch::Approx(std::numbers::pi).margin(0.05));

    // Higher to the south, the same circle runs the other way.
    const auto flipped = contours(grid, field(grid, [](const Vec3& p) { return -p.z; }), -0.5);
    REQUIRE(flipped.size() == 1);
    CHECK(turning(flipped.front()) == Catch::Approx(-std::numbers::pi).margin(0.05));
}

TEST_CASE("contours are absent beyond the field and separate for separate hills",
          "[geodesic][contours]") {
    const Grid grid = unwrap(Grid::create(16));
    const auto values = field(grid, [](const Vec3& p) { return p.z; });
    CHECK(contours(grid, values, 1.5).empty());
    CHECK(contours(grid, values, -1.5).empty());

    // Two hills, at the poles of x.
    const auto hills = field(grid, [](const Vec3& p) { return std::abs(p.x); });
    const auto lines = contours(grid, hills, 0.8);
    REQUIRE(lines.size() == 2);
    for (const Contour& line : lines) {
        CHECK(turning(line) > 0.0);
        CHECK(std::abs(line.front().direction.x) == Catch::Approx(0.8).margin(1e-2));
    }

    // The same inputs give the same lines.
    const auto again = contours(grid, hills, 0.8);
    REQUIRE(again.size() == lines.size());
    for (std::size_t i = 0; i < lines.size(); ++i) {
        REQUIRE(again[i].size() == lines[i].size());
        for (std::size_t j = 0; j < lines[i].size(); ++j) {
            REQUIRE(again[i][j].direction == lines[i][j].direction);
        }
    }
}

TEST_CASE("simplified contours stay within tolerance of what they leave out",
          "[geodesic][contours]") {
    const Grid grid = unwrap(Grid::create(40));
    const auto values = field(grid, [](const Vec3& p) {
        return p.z + (0.1 * ws::dmath::sin(9.0 * p.x)) + (0.05 * ws::dmath::cos(13.0 * p.y));
    });
    const auto lines = contours(grid, values, 0.3);
    REQUIRE_FALSE(lines.empty());
    constexpr double tolerance = 0.01;
    for (const Contour& line : lines) {
        const auto kept = simplify(line, tolerance);
        REQUIRE(kept.size() >= std::min<std::size_t>(3, line.size()));
        REQUIRE(kept.size() <= line.size());
        if (line.size() > 40) {
            CHECK(kept.size() < line.size());
        }
        // Each point left out lies close to the polyline through the kept ones.
        for (std::size_t k = 0; k < kept.size(); ++k) {
            const std::size_t from = kept[k];
            const std::size_t to = kept[(k + 1) % kept.size()];
            const Vec3& a = line[from].direction;
            const Vec3& b = line[to].direction;
            for (std::size_t i = (from + 1) % line.size(); i != to; i = (i + 1) % line.size()) {
                const Vec3& p = line[i].direction;
                const double off =
                    std::min({angle(p, a), angle(p, b),
                              std::abs(std::asin(ws::dmath::dot(
                                  p, ws::dmath::normalized(ws::dmath::cross(a, b)))))});
                REQUIRE(off <= tolerance + 1e-12);
            }
        }
    }
}
