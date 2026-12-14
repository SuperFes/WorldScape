#include <ws/hydrology/drainage.hpp>

#include <ws/dmath/math.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <set>
#include <vector>

using namespace ws::hydrology;
using Catch::Approx;
using ws::geodesic::CellId;
using ws::geodesic::Grid;
using ws::testing::unwrap;

namespace {

Grid grid() {
    return unwrap(Grid::create(Grid::frequency_for_cells(2562)));
}

// A round island rising to 1 km, with a hollow on one flank when `hollow`.
std::vector<double> island(const Grid& g, bool hollow) {
    const ws::dmath::Vec3 top{.z = 1.0};
    const ws::dmath::Vec3 pit = ws::dmath::normalized(ws::dmath::Vec3{.x = 0.35, .z = 1.0});
    std::vector<double> h(g.cell_count());
    for (CellId c = 0; c < g.cell_count(); ++c) {
        const ws::dmath::Vec3 d = g.centre(c);
        h[c] = (2.0 * ws::dmath::dot(d, top)) - 1.0;
        if (hollow && ws::dmath::dot(d, pit) > 0.995) {
            h[c] -= 0.3;
        }
    }
    return h;
}

} // namespace

TEST_CASE("runoff is what falls less what the warmth evaporates", "[hydrology]") {
    CHECK(runoff_mm(0.0, 20.0) == 0.0);
    // Too cold to evaporate: all of it runs off.
    CHECK(runoff_mm(500.0, -5.0) == Approx(500.0));
    // Wet and cool keeps most; hot and dry keeps little.
    CHECK(runoff_mm(2000.0, 5.0) > 1500.0);
    CHECK(runoff_mm(200.0, 28.0) < 20.0);
    CHECK(runoff_mm(1200.0, 15.0) > runoff_mm(800.0, 15.0));
    CHECK(runoff_mm(1000.0, 10.0) > runoff_mm(1000.0, 25.0));
}

TEST_CASE("every cell drains downhill to the sea, and no water is lost", "[hydrology]") {
    const Grid g = grid();
    for (const bool hollow : {false, true}) {
        const std::vector<double> h = island(g, hollow);
        const std::vector<double> runoff(g.cell_count(), 500.0);
        const Drainage d = drain(g, h, runoff);
        double total = 0.0;
        double into_sea = 0.0;
        for (CellId c = 0; c < g.cell_count(); ++c) {
            REQUIRE(d.surface_km[c] >= h[c]);
            if (h[c] < 0.0) {
                REQUIRE(d.receiver[c] == no_cell);
                continue;
            }
            REQUIRE(d.receiver[c] != no_cell);
            REQUIRE(d.surface_km[d.receiver[c]] < d.surface_km[c]);
            total += d.discharge[c] - [&] {
                double in = 0.0;
                for (const CellId n : g.neighbours(c)) {
                    in += d.receiver[n] == c ? d.discharge[n] : 0.0;
                }
                return in;
            }();
            if (h[d.receiver[c]] < 0.0) {
                into_sea += d.discharge[c];
            }
        }
        CHECK(into_sea == Approx(total));
        CHECK(total > 0.0);
        // A hollow is filled to where it spills, so the water crosses it.
        bool filled = false;
        for (CellId c = 0; c < g.cell_count(); ++c) {
            filled = filled || d.surface_km[c] > h[c] + 0.01;
        }
        CHECK(filled == hollow);
    }
}

TEST_CASE("rivers run from their sources to the sea or a larger river", "[hydrology]") {
    const Grid g = grid();
    const std::vector<double> h = island(g, true);
    const std::vector<double> runoff(g.cell_count(), 800.0);
    const Drainage d = drain(g, h, runoff);
    const double least = 2000.0;
    const std::vector<River> found = rivers(g, d, least);
    REQUIRE(found.size() > 3);

    std::set<CellId> river_cells;
    for (const River& r : found) {
        river_cells.insert(r.cells.begin(), r.cells.end() - 1);
    }
    double previous = -1.0;
    for (const River& r : found) {
        REQUIRE(r.cells.size() >= 2);
        // Each cell flows into the next, carrying more as it goes.
        for (std::size_t i = 0; i + 1 < r.cells.size(); ++i) {
            REQUIRE(d.receiver[r.cells[i]] == r.cells[i + 1]);
            REQUIRE(d.discharge[r.cells[i]] >= least);
            if (i > 0) {
                REQUIRE(d.discharge[r.cells[i]] >= d.discharge[r.cells[i - 1]]);
            }
        }
        // It ends in the sea or on another river.
        const CellId end = r.cells.back();
        REQUIRE((h[end] < 0.0 || river_cells.contains(end)));
        // Largest first.
        const double carried = d.discharge[r.cells[r.cells.size() - 2]];
        if (previous >= 0.0) {
            REQUIRE(carried <= previous);
        }
        previous = carried;
    }
    // Every cell carrying enough is on a river.
    for (CellId c = 0; c < g.cell_count(); ++c) {
        if (h[c] >= 0.0 && d.discharge[c] >= least) {
            REQUIRE(river_cells.contains(c));
        }
    }
}
