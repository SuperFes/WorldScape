#include "state.hpp"

#include <ws/core/assert.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace ws::tectonics {

using geodesic::CellId;

namespace {

// Land wears down in proportion to its height above sea level: a range loses about 63% of its
// height in this time, about what took the Appalachians from Himalayan heights to today.
constexpr double erosion_time_myr = 100.0;
// Share of eroded sediment that passes the continental shelf and is lost down the trenches with
// the ocean floor it settles on; the rest stays on the continent's margins.
constexpr double sediment_lost_share = 0.25;
// Crust much thicker than this cannot hold itself up: its hot lower part flows out sideways
// (gravitational collapse), which is what caps Earth's mountains near 8 km.
constexpr double collapse_thickness_km = 75.0;
// Collapse is a flow, not an instant: each step moves at most this many halvings of the excess,
// and what remains carries over to the next step.
constexpr int collapse_passes = 8;
// Oceanic crust thickened this far by arcs and sediment has become continental.
constexpr double accretion_thickness_km = 20.0;
// Elevation change per km of crust thickness change (Airy isostasy, see crust.cpp).
constexpr double isostatic_rise = (3.3 - 2.75) / 3.3;

// Crust changes made through the world view. Several world cells can show the same plate cell;
// each then carries its share of a change, so a plate cell shown twice moves by the mean.
class SurfaceView {
public:
    SurfaceView(detail::State& m, std::span<const PlateId> owner, std::span<const CellId> local)
        : m_(m), owner_(owner), local_(local), shown_(m.plates.size() * m.grid.cell_count(), 0) {
        for (CellId c = 0; c < m.grid.cell_count(); ++c) {
            ++shown_.at(key(c));
        }
    }

    [[nodiscard]] Crust& crust(CellId c) { return m_.plates[owner_[c]].crust.at(local_[c]); }

    // Adds `volume` (km of thickness times steradians) spread over world cell c.
    void add_volume(CellId c, double volume) {
        crust(c).thickness_km += volume / (m_.grid.area(c) * shown_.at(key(c)));
        WS_ASSERT(crust(c).thickness_km > 0.0, "crust thickness must stay positive");
    }

private:
    [[nodiscard]] std::size_t key(CellId c) const {
        return (std::size_t{owner_[c]} * m_.grid.cell_count()) + local_[c];
    }

    detail::State& m_;
    std::span<const PlateId> owner_;
    std::span<const CellId> local_;
    std::vector<std::uint16_t> shown_;
};

// Groups the world cells showing continental crust into landmasses: cells sharing an edge belong
// to the same one, whichever plates they are on. Labels follow the lowest cell id in each.
std::vector<std::uint32_t> label_landmasses(const geodesic::Grid& grid, SurfaceView& view) {
    constexpr std::uint32_t unlabelled = std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> label(grid.cell_count(), unlabelled);
    std::vector<CellId> frontier;
    std::uint32_t next = 0;
    const auto continental = [&](CellId c) { return view.crust(c).type == CrustType::Continental; };
    for (CellId start = 0; start < grid.cell_count(); ++start) {
        if (label[start] != unlabelled || !continental(start)) {
            continue;
        }
        label[start] = next;
        frontier.assign(1, start);
        while (!frontier.empty()) {
            const CellId c = frontier.back();
            frontier.pop_back();
            for (const CellId n : grid.neighbours(c)) {
                if (label[n] == unlabelled && continental(n)) {
                    label[n] = next;
                    frontier.push_back(n);
                }
            }
        }
        ++next;
    }
    return label;
}

// The landmass that sediment at `c` comes from: its own if continental, else that of a
// continental neighbour, the lowest-numbered when there are several. `none` for open ocean.
std::uint32_t source_landmass(const geodesic::Grid& grid, SurfaceView& view,
                              std::span<const std::uint32_t> landmass, CellId c,
                              std::uint32_t none) {
    if (view.crust(c).type == CrustType::Continental) {
        return landmass[c];
    }
    std::uint32_t found = none;
    for (const CellId n : grid.neighbours(c)) {
        if (view.crust(n).type == CrustType::Continental) {
            found = std::min(found, landmass[n]);
        }
    }
    return found;
}

// Land wears down and the sediment is washed to its landmass's submerged edge: drowned continental
// margins and the strip of ocean floor along the coast, filled towards sea level. A share is
// carried further out, as is whatever the edge cannot hold, and is lost. Sediment on ocean floor
// rides with it: along a trench it is carried down, along a quiet margin it builds up until it
// becomes continental.
void erode(detail::State& m, SurfaceView& view) {
    const geodesic::Grid& grid = m.grid;
    const double share = m.time_step / erosion_time_myr;
    constexpr std::uint32_t none = std::numeric_limits<std::uint32_t>::max();
    const std::vector<std::uint32_t> landmass = label_landmasses(grid, view);
    std::vector<std::uint32_t> source(grid.cell_count(), none);
    std::vector<double> eroded;
    std::vector<double> capacity;
    const auto grow = [](std::vector<double>& v, std::uint32_t id) {
        if (v.size() <= id) {
            v.resize(std::size_t{id} + 1, 0.0);
        }
    };
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        const std::uint32_t id = source_landmass(grid, view, landmass, c, none);
        if (id == none) {
            continue;
        }
        source[c] = id;
        grow(eroded, id);
        grow(capacity, id);
        const double height = elevation_km(view.crust(c));
        if (height > 0.0) {
            const double volume = share * (height / isostatic_rise) * grid.area(c);
            view.add_volume(c, -volume);
            eroded[id] += volume;
        } else {
            capacity[id] += (-height / isostatic_rise) * grid.area(c);
        }
    }
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        const std::uint32_t id = source[c];
        if (id == none || capacity[id] <= 0.0) {
            continue;
        }
        const double height = elevation_km(view.crust(c));
        if (height >= 0.0) {
            continue;
        }
        const double kept = std::min((1.0 - sediment_lost_share) * eroded[id], capacity[id]);
        const double room = (-height / isostatic_rise) * grid.area(c);
        view.add_volume(c, kept * (room / capacity[id]));
    }
}

// Each pass moves half of every over-thick cell's excess to its thinner neighbours, in proportion
// to how much thinner they are. The hot lower crust flows within the continent, so continental
// neighbours take it when there are any; only cells that are or just became over-thick are
// visited.
struct Move {
    CellId cell = 0;
    double volume = 0.0;
};

// Queues the moves that take half of `c`'s excess to its thinner neighbours, in proportion to how
// much thinner they are, preferring continental neighbours when any is thinner.
void spread_excess(const geodesic::Grid& grid, SurfaceView& view, CellId c,
                   std::vector<Move>& moves) {
    const double t = view.crust(c).thickness_km;
    const double excess = t - collapse_thickness_km;
    if (excess <= 0.0) {
        return;
    }
    const auto drop_to = [&](CellId n, bool continental_only) {
        const Crust& other = view.crust(n);
        if (continental_only && other.type != CrustType::Continental) {
            return 0.0;
        }
        return std::max(t - other.thickness_km, 0.0);
    };
    const auto total_drop = [&](bool continental_only) {
        double total = 0.0;
        for (const CellId n : grid.neighbours(c)) {
            total += drop_to(n, continental_only);
        }
        return total;
    };
    bool continental_only = true;
    double total = total_drop(true);
    if (total <= 0.0) {
        continental_only = false;
        total = total_drop(false);
    }
    if (total <= 0.0) {
        return;
    }
    for (const CellId n : grid.neighbours(c)) {
        const double volume = 0.5 * excess * (drop_to(n, continental_only) / total) * grid.area(c);
        moves.push_back(Move{.cell = c, .volume = -volume});
        moves.push_back(Move{.cell = n, .volume = volume});
    }
}

void collapse(detail::State& m, SurfaceView& view) {
    const geodesic::Grid& grid = m.grid;
    std::vector<CellId> work;
    for (CellId c = 0; c < grid.cell_count(); ++c) {
        if (view.crust(c).thickness_km > collapse_thickness_km) {
            work.push_back(c);
        }
    }
    std::vector<Move> moves;
    for (int pass = 0; pass < collapse_passes && !work.empty(); ++pass) {
        moves.clear();
        for (const CellId c : work) {
            spread_excess(grid, view, c, moves);
        }
        std::vector<CellId> next;
        next.reserve(moves.size());
        for (const Move& move : moves) {
            view.add_volume(move.cell, move.volume);
            next.push_back(move.cell);
        }
        std::ranges::sort(next);
        const auto [first, last] = std::ranges::unique(next);
        next.erase(first, last);
        std::erase_if(
            next, [&](CellId c) { return view.crust(c).thickness_km <= collapse_thickness_km; });
        work = std::move(next);
    }
}

} // namespace

void reshape_surface(detail::State& m, std::span<const PlateId> owner,
                     std::span<const CellId> local) {
    SurfaceView view(m, owner, local);
    erode(m, view);
    collapse(m, view);
    for (CellId c = 0; c < m.grid.cell_count(); ++c) {
        Crust& crust = view.crust(c);
        if (crust.type == CrustType::Oceanic && crust.thickness_km >= accretion_thickness_km) {
            crust.type = CrustType::Continental;
            crust.age_myr = 0.0;
        }
    }
}

} // namespace ws::tectonics
