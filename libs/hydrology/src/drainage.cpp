#include <ws/hydrology/drainage.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cstddef>
#include <functional>
#include <queue>
#include <ranges>
#include <utility>

namespace ws::hydrology {

using geodesic::CellId;

namespace {

constexpr double canonical_radius_m = 6371.0e3;
constexpr double seconds_per_year = 365.25 * 24.0 * 3600.0;
// Evaporation the warmth of each degree of mean temperature could drive, in mm a year: about
// 1500 mm where it is 26 C.
constexpr double evaporation_per_degree_mm = 58.0;
// Shape of Fu's form of the Budyko curve: how readily water evaporates when it could.
constexpr double budyko_shape = 2.6;
// How much higher each cell of a filled hollow stands than the one it drains to, in km.
constexpr double fill_rise_km = 1e-7;

} // namespace

double runoff_mm(double precipitation_mm, double mean_c) noexcept {
    if (!(precipitation_mm > 0.0)) {
        return 0.0;
    }
    const double aridity = evaporation_per_degree_mm * std::max(mean_c, 0.0) / precipitation_mm;
    // Fu: evaporation over precipitation is 1 + aridity - (1 + aridity^w)^(1/w).
    const double kept =
        dmath::pow(1.0 + dmath::pow(aridity, budyko_shape), 1.0 / budyko_shape) - aridity;
    return precipitation_mm * std::clamp(kept, 0.0, 1.0);
}

Drainage drain(const geodesic::Grid& grid, std::span<const double> height_km,
               std::span<const double> runoff_mm) {
    const std::size_t n = grid.cell_count();
    WS_ASSERT(height_km.size() == n, "one height per cell");
    WS_ASSERT(runoff_mm.size() == n, "one runoff per cell");
    Drainage d{.surface_km = std::vector<double>(height_km.begin(), height_km.end()),
               .receiver = std::vector<CellId>(n, no_cell),
               .discharge = std::vector<double>(n, 0.0)};
    // Priority flood: cells are reached lowest first from the sea, each from its lowest
    // neighbour already reached, which is where it drains.
    using Entry = std::pair<double, CellId>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<>> open;
    std::vector<bool> reached(n, false);
    for (CellId c = 0; c < n; ++c) {
        if (height_km[c] < 0.0) {
            reached[c] = true;
            open.emplace(height_km[c], c);
        }
    }
    if (open.empty() && n > 0) {
        // No sea: the lowest ground is where everything drains.
        const auto lowest =
            static_cast<CellId>(std::ranges::min_element(height_km) - height_km.begin());
        reached[lowest] = true;
        open.emplace(height_km[lowest], lowest);
    }
    std::vector<CellId> order;
    order.reserve(n);
    while (!open.empty()) {
        const auto [surface, c] = open.top();
        open.pop();
        order.push_back(c);
        for (const CellId next : grid.neighbours(c)) {
            if (reached[next]) {
                continue;
            }
            reached[next] = true;
            d.surface_km[next] = std::max(height_km[next], surface + fill_rise_km);
            d.receiver[next] = c;
            open.emplace(d.surface_km[next], next);
        }
    }
    // Downstream last: each cell's water, its own and all it gathered, passes on in turn.
    for (CellId c = 0; c < n; ++c) {
        if (d.receiver[c] != no_cell) {
            const double area_m2 = grid.area(c) * canonical_radius_m * canonical_radius_m;
            d.discharge[c] = std::max(runoff_mm[c], 0.0) * 1e-3 * area_m2 / seconds_per_year;
        }
    }
    for (const CellId c : std::views::reverse(order)) {
        if (const CellId to = d.receiver[c]; to != no_cell) {
            d.discharge[to] += d.discharge[c];
        }
    }
    return d;
}

std::vector<River> rivers(const geodesic::Grid& grid, const Drainage& drainage,
                          double min_discharge) {
    const std::size_t n = grid.cell_count();
    const auto is_river = [&](CellId c) {
        return drainage.receiver[c] != no_cell && drainage.discharge[c] >= min_discharge;
    };
    // Rivers flowing into each cell.
    std::vector<std::vector<CellId>> inflows(n);
    for (CellId c = 0; c < n; ++c) {
        if (is_river(c)) {
            inflows[drainage.receiver[c]].push_back(c);
        }
    }
    struct Found {
        River river;
        // What it carries where it ends.
        double discharge = 0.0;
    };
    std::vector<Found> found;
    // Where each river still to trace ends, and the cell upstream of that it carries on from.
    std::vector<std::pair<CellId, CellId>> ends;
    for (CellId c = 0; c < n; ++c) {
        if (is_river(c) && drainage.receiver[drainage.receiver[c]] == no_cell) {
            ends.emplace_back(drainage.receiver[c], c);
        }
    }
    while (!ends.empty()) {
        const auto [end, last] = ends.back();
        ends.pop_back();
        std::vector<CellId> upstream{end, last};
        CellId at = last;
        while (!inflows[at].empty()) {
            const auto& in = inflows[at];
            const CellId main = *std::ranges::max_element(in, [&](CellId a, CellId b) {
                return drainage.discharge[a] < drainage.discharge[b] ||
                       (drainage.discharge[a] == drainage.discharge[b] && a > b);
            });
            for (const CellId branch : in) {
                if (branch != main) {
                    ends.emplace_back(at, branch);
                }
            }
            upstream.push_back(main);
            at = main;
        }
        std::ranges::reverse(upstream);
        found.push_back(
            {.river = River{.cells = std::move(upstream)}, .discharge = drainage.discharge[last]});
    }
    std::ranges::sort(found, [](const Found& a, const Found& b) {
        return a.discharge > b.discharge ||
               (a.discharge == b.discharge && a.river.cells.front() < b.river.cells.front());
    });
    std::vector<River> out;
    out.reserve(found.size());
    for (Found& f : found) {
        out.push_back(std::move(f.river));
    }
    return out;
}

} // namespace ws::hydrology
