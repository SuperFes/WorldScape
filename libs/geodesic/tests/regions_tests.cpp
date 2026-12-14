#include <ws/geodesic/regions.hpp>

#include <ws/dmath/math.hpp>
#include <ws/dmath/random.hpp>
#include <ws/geodesic/contours.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <functional>
#include <numbers>
#include <vector>

using namespace ws::geodesic;
using ws::dmath::Vec3;
using ws::testing::unwrap;

namespace {

std::vector<std::uint32_t> label(const Grid& grid,
                                 const std::function<std::uint32_t(const Vec3&)>& f) {
    std::vector<std::uint32_t> out(grid.cell_count());
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        out[c] = f(grid.centre(c));
    }
    return out;
}

std::vector<double> even(const Grid& grid) {
    return std::vector<double>(grid.cell_count(), 1.0);
}

// Patches of three labels around scattered seeds, so borders meet three at a time, with islands
// inside them and lakes inside the islands, so regions have holes.
std::uint32_t blotches(const Vec3& p) {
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
    const Vec3 island = ws::dmath::normalized(Vec3{.x = 0.3, .y = -0.5, .z = 0.8});
    const double from_island = ws::dmath::dot(p, island);
    if (from_island > 0.995) {
        return 4;
    }
    if (from_island > 0.97) {
        return 3;
    }
    return nearest % 3;
}

// Whether `p` lies on the left of the closed outline: its winding number around p, projected
// stereographically from p's antipode so orientation seen from outside is kept.
bool on_left(const std::vector<Vec3>& outline, const Vec3& p) {
    const Vec3 helper = std::abs(p.z) < 0.9 ? Vec3{.z = 1.0} : Vec3{.x = 1.0};
    const Vec3 e1 = ws::dmath::normalized(ws::dmath::cross(helper, p));
    const Vec3 e2 = ws::dmath::cross(p, e1);
    const auto project = [&](const Vec3& q) {
        const double s = 1.0 + ws::dmath::dot(q, p);
        return std::pair{ws::dmath::dot(q, e1) / s, ws::dmath::dot(q, e2) / s};
    };
    double turned = 0.0;
    double area = 0.0;
    for (std::size_t i = 0; i < outline.size(); ++i) {
        const auto [ax, ay] = project(outline[i]);
        const auto [bx, by] = project(outline[(i + 1) % outline.size()]);
        turned += ws::dmath::atan2((ax * by) - (ay * bx), (ax * bx) + (ay * by));
        area += (ax * by) - (ay * bx);
    }
    // Counter-clockwise in the plane, the left is the bounded side: p is on it when the outline
    // winds around p. Clockwise, the left runs out to infinity: p is on it unless wound around.
    const bool wound = std::abs(turned) > std::numbers::pi;
    return area > 0.0 ? wound : !wound;
}

// The region whose every outline holds p on its left; none or several means the outlines fail
// to tile the sphere.
std::vector<RegionId> regions_holding(const Regions& r, const Vec3& p) {
    std::vector<RegionId> out;
    for (RegionId id = 0; id < r.regions.size(); ++id) {
        bool inside = true;
        for (const std::uint32_t o : r.regions[id].outlines) {
            inside = inside && on_left(outline_points(r, r.outlines[o]), p);
        }
        if (inside) {
            out.push_back(id);
        }
    }
    return out;
}

double angle(const Vec3& a, const Vec3& b) {
    return ws::dmath::atan2(ws::dmath::length(ws::dmath::cross(a, b)), ws::dmath::dot(a, b));
}

} // namespace

TEST_CASE("one label makes one region with no border", "[geodesic][regions]") {
    const Grid grid = unwrap(Grid::create(8));
    const Regions r = regions(grid, std::vector<std::uint32_t>(grid.cell_count(), 4), even(grid));
    REQUIRE(r.regions.size() == 1);
    CHECK(r.regions[0].label == 4);
    CHECK(r.regions[0].cells == grid.cell_count());
    CHECK(r.chains.empty());
    CHECK(r.outlines.empty());
}

TEST_CASE("two hemispheres share one closed border", "[geodesic][regions]") {
    const Grid grid = unwrap(Grid::create(12));
    const Regions r =
        regions(grid, label(grid, [](const Vec3& p) { return p.z > 0.1 ? 1U : 0U; }), even(grid));
    REQUIRE(r.regions.size() == 2);
    REQUIRE(r.chains.size() == 1);
    CHECK(r.chains[0].closed);
    REQUIRE(r.outlines.size() == 2);
    for (const Regions::Region& region : r.regions) {
        REQUIRE(region.outlines.size() == 1);
    }
    const RegionId north = r.region_of_cell[grid.nearest({.z = 1.0})];
    CHECK(r.regions[north].label == 1);
    CHECK(regions_holding(r, {.z = 1.0}) == std::vector<RegionId>{north});
    CHECK(regions_holding(r, {.z = -1.0}) == std::vector<RegionId>{1 - north});
}

TEST_CASE("regions tile the sphere exactly", "[geodesic][regions]") {
    const Grid grid = unwrap(Grid::create(16));
    const Regions r = regions(grid, label(grid, blotches), even(grid));
    // Holes and three-way junctions are both present.
    bool holes = false;
    bool junctions = false;
    for (const Regions::Region& region : r.regions) {
        holes = holes || region.outlines.size() > 1;
    }
    for (const Regions::Chain& chain : r.chains) {
        junctions = junctions || !chain.closed;
        REQUIRE(chain.left != chain.right);
    }
    CHECK(holes);
    CHECK(junctions);

    // Every outline closes, each part starting where the previous one ended.
    for (const Regions::Outline& o : r.outlines) {
        for (std::size_t i = 0; i < o.parts.size(); ++i) {
            const auto end = [&](const Regions::Part& p, bool last) {
                const auto& pts = r.chains[p.chain].points;
                return (last != p.reversed) ? pts.back() : pts.front();
            };
            const Regions::Part& a = o.parts[i];
            const Regions::Part& b = o.parts[(i + 1) % o.parts.size()];
            if (!r.chains[a.chain].closed) {
                REQUIRE(end(a, true) == end(b, false));
            }
        }
    }

    // Each direction lies in exactly one region; away from borders, its nearest cell's.
    ws::dmath::Rng rng{5};
    int agree = 0;
    constexpr int samples = 400;
    for (int i = 0; i < samples; ++i) {
        const Vec3 p =
            ws::dmath::normalized(Vec3{.x = rng.normal(), .y = rng.normal(), .z = rng.normal()});
        const auto holding = regions_holding(r, p);
        REQUIRE(holding.size() == 1);
        agree += holding[0] == r.region_of_cell[grid.nearest(p)] ? 1 : 0;
    }
    CHECK(agree > samples * 9 / 10);
}

TEST_CASE("firmer margins push the border away", "[geodesic][regions]") {
    const Grid grid = unwrap(Grid::create(12));
    const auto labels = label(grid, [](const Vec3& p) { return p.z > 0.0 ? 1U : 0U; });
    std::vector<double> firm_north(grid.cell_count());
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        firm_north[c] = labels[c] == 1 ? 3.0 : 1.0;
    }
    const auto mean_z = [](const Regions& r) {
        double sum = 0.0;
        for (const Vec3& p : r.chains[0].points) {
            sum += p.z;
        }
        return sum / static_cast<double>(r.chains[0].points.size());
    };
    CHECK(mean_z(regions(grid, labels, firm_north)) < mean_z(regions(grid, labels, even(grid))));
}

TEST_CASE("region tracing is deterministic", "[geodesic][regions][determinism]") {
    const Grid grid = unwrap(Grid::create(10));
    const Regions r = regions(grid, label(grid, blotches), even(grid));
    std::uint64_t h = 0xcbf29ce484222325ULL;
    const auto mix = [&](std::uint64_t v) { h = (h ^ v) * 0x100000001b3ULL; };
    for (const Regions::Chain& chain : r.chains) {
        mix(chain.left);
        mix(chain.right);
        for (const Vec3& p : chain.points) {
            mix(std::bit_cast<std::uint64_t>(p.x));
            mix(std::bit_cast<std::uint64_t>(p.y));
            mix(std::bit_cast<std::uint64_t>(p.z));
        }
    }
    for (const Regions::Outline& o : r.outlines) {
        for (const Regions::Part& p : o.parts) {
            mix((std::uint64_t{p.chain} << 1U) | (p.reversed ? 1U : 0U));
        }
    }
    INFO("hash " << h);
    CHECK(h == 0xafb14801dfd3733cULL);
}

TEST_CASE("open paths simplify within tolerance and keep their ends", "[geodesic][contours]") {
    std::vector<Vec3> path;
    for (int i = 0; i <= 200; ++i) {
        const double t = i / 200.0;
        path.push_back(
            ws::dmath::normalized(Vec3{.x = t, .y = 0.02 * ws::dmath::sin(40.0 * t), .z = 1.0}));
    }
    constexpr double tolerance = 0.002;
    const auto kept = simplify_path(path, tolerance);
    REQUIRE(kept.front() == 0);
    REQUIRE(kept.back() == path.size() - 1);
    CHECK(kept.size() < path.size() / 2);
    for (std::size_t k = 0; k + 1 < kept.size(); ++k) {
        for (std::size_t i = kept[k] + 1; i < kept[k + 1]; ++i) {
            // Distance to the chord, measured through its great circle's normal.
            const Vec3 n =
                ws::dmath::normalized(ws::dmath::cross(path[kept[k]], path[kept[k + 1]]));
            CHECK(std::abs(ws::dmath::asin(ws::dmath::dot(path[i], n))) <= tolerance + 1e-12);
        }
    }
    CHECK(angle(path[kept[0]], path.front()) == 0.0);
}
