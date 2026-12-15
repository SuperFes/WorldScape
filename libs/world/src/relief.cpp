#include <ws/world/relief.hpp>

#include <ws/core/assert.hpp>
#include <ws/core/log.hpp>
#include <ws/geodesic/contours.hpp>

#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <span>

namespace ws::world {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("world.relief");
    return id;
}

// Cells checked when settling each level's constant: enough to outvote any cell a dropped loop
// left on the wrong side.
constexpr std::size_t checked_cells = 257;

// Easing widths in cells, each spanning the climb from the contour below to the one above: narrow
// enough for the steepest slopes the simulation resolves, wide enough that gentle ones ramp
// rather than terrace.
constexpr double min_cells = 0.5;
constexpr double max_cells = 16.0;
// Contours lie this share of their height above or below the sea apart, within the finest and
// coarsest intervals: close where the ground lies close to the sea, as most land does.
constexpr double interval_share = 0.25;
// Where the sculpted levels stray from the simulation, by up to this many contour intervals.
constexpr double stray_intervals = 2.0;

// Contours are smoothed along their length over this many cells, taking out the zigzag a line
// between cells takes while keeping every bend the simulation resolves.
constexpr double smoothing_cells = 0.6;
// Simplification tolerances tried: this share of a cell, halved this many times, close enough
// that smoothed curves stay curves.
constexpr double tolerance_cells = 1.0 / 16.0;
constexpr int tolerance_halvings = 4;

struct Level {
    std::vector<model::Uplift> uplifts;
    // Plus one for an uplift raising the high side, minus one for one lowering the low side.
    std::vector<int> signs;
};

// The loop through the kept points of the contour, each easing over the distance the ground takes
// to climb `span_km` there.
Result<model::SurfaceLoop> loop_through(const geodesic::Contour& contour,
                                        std::span<const std::size_t> kept, double span_km,
                                        double cell_angle, double radius_m) {
    std::vector<model::SurfaceLoop::Vertex> vertices;
    vertices.reserve(kept.size());
    for (const std::size_t i : kept) {
        const geodesic::ContourPoint& p = contour[i];
        const double run = p.slope > 0.0 ? span_km / p.slope : max_cells * cell_angle;
        const double angle = std::clamp(run, min_cells * cell_angle, max_cells * cell_angle);
        vertices.push_back({.direction = p.direction, .width = angle * radius_m});
    }
    return model::SurfaceLoop::create(std::move(vertices));
}

// The contour as a loop, simplified as far as it stays one that does not cross itself, or whole.
std::optional<model::SurfaceLoop> simplest_loop(const geodesic::Contour& contour, double span_km,
                                                double cell_angle, double radius_m) {
    double tolerance = tolerance_cells * cell_angle;
    for (int halvings = 0; halvings <= tolerance_halvings; ++halvings) {
        if (auto loop = loop_through(contour, geodesic::simplify(contour, tolerance), span_km,
                                     cell_angle, radius_m)) {
            return std::move(*loop);
        }
        tolerance *= 0.5;
    }
    std::vector<std::size_t> every(contour.size());
    for (std::size_t i = 0; i < every.size(); ++i) {
        every[i] = i;
    }
    if (auto loop = loop_through(contour, every, span_km, cell_angle, radius_m)) {
        return std::move(*loop);
    }
    return std::nullopt;
}

// The contour as an uplift's outline: smoothed, or as traced where smoothing would make it cross
// itself, as across a neck narrower than the smoothing. Nothing when even that is no valid loop,
// as for one too small to tell its points apart.
std::optional<model::SurfaceLoop> outline(const geodesic::Contour& contour, double span_km,
                                          double cell_angle, double radius_m, Relief& relief) {
    if (auto loop = simplest_loop(geodesic::smoothed(contour, smoothing_cells * cell_angle),
                                  span_km, cell_angle, radius_m)) {
        return loop;
    }
    ++relief.unsmoothed_loops;
    return simplest_loop(contour, span_km, cell_angle, radius_m);
}

model::SurfaceLoop reversed(const model::SurfaceLoop& loop) {
    std::vector<model::SurfaceLoop::Vertex> v(loop.vertices().rbegin(), loop.vertices().rend());
    auto flipped = model::SurfaceLoop::create(std::move(v));
    WS_ASSERT(flipped.has_value(), "a valid loop stays valid reversed");
    return std::move(*flipped);
}

// Every contour loop at `level` as an uplift of `height_km`, easing over the climb of twice that:
// from the contour below to the one above.
Level sculpt_level(const geodesic::Grid& grid, std::span<const double> elevation, double level,
                   double height_km, double cell_angle, double radius_m, double metres_per_km,
                   double band_m, Relief& relief) {
    Level found;
    for (const geodesic::Contour& contour : geodesic::contours(grid, elevation, level)) {
        auto loop = outline(contour, 2.0 * height_km, cell_angle, radius_m, relief);
        if (!loop) {
            ++relief.dropped_loops;
            continue;
        }
        int sign = 1;
        if (loop->enclosed_area() > 2.0 * std::numbers::pi) {
            loop = reversed(*loop);
            sign = -1;
        }
        relief.vertices += loop->edge_count();
        found.signs.push_back(sign);
        found.uplifts.push_back(
            model::Uplift{.loop = std::make_shared<const model::SurfaceLoop>(std::move(*loop)),
                          .height = sign * height_km * metres_per_km,
                          .reference_radius = radius_m,
                          .band = band_m});
    }
    return found;
}

// Above the level or not, less what the loops covering a cell say: the same everywhere the loops
// are faithful, so the most common value is the level's constant.
struct Residue {
    std::vector<int> values;

    [[nodiscard]] int most_common() const {
        std::map<int, std::size_t> votes;
        for (const int v : values) {
            ++votes[v];
        }
        return std::ranges::max_element(votes, {}, [](const auto& v) { return v.second; })->first;
    }
};

Residue residue_at(const geodesic::Grid& grid, std::span<const double> elevation, double level,
                   const Level& found, std::size_t step) {
    Residue r;
    for (geodesic::CellId c = 0; c < grid.cell_count(); c += static_cast<geodesic::CellId>(step)) {
        // The simulation places a contour no closer than a cell, so only cells with every
        // neighbour on their side of it say which side the outlines should put them.
        const bool above = elevation[c] >= level;
        if (!std::ranges::all_of(grid.neighbours(c), [&](geodesic::CellId n) {
                return (elevation[n] >= level) == above;
            })) {
            continue;
        }
        int covered = 0;
        for (std::size_t i = 0; i < found.uplifts.size(); ++i) {
            if (found.uplifts[i].loop->nearest(grid.centre(c)).signed_angle < 0.0) {
                covered += found.signs[i];
            }
        }
        r.values.push_back((above ? 1 : 0) - covered);
    }
    return r;
}

// Contour levels strictly between `lowest` and `highest`, one at the sea and the rest apart by
// a share of their height from it.
std::vector<double> contour_levels(double sea, double lowest, double highest) {
    const auto gap = [](double from_sea) {
        return std::clamp(interval_share * from_sea, finest_relief_interval_km, relief_interval_km);
    };
    std::vector<double> levels;
    double level = sea;
    while (level > lowest) {
        levels.push_back(level);
        level -= gap(sea - level);
    }
    std::ranges::reverse(levels);
    level = sea + gap(0.0);
    while (level < highest) {
        levels.push_back(level);
        level += gap(level - sea);
    }
    std::erase_if(levels, [&](double l) { return l >= highest; });
    return levels;
}

} // namespace

Relief tectonic_relief(const tectonics::Simulation& simulation, double radius_m, double relief_m,
                       double sea_level_m) {
    const geodesic::Grid& grid = simulation.grid();
    std::vector<double> elevation(grid.cell_count());
    for (geodesic::CellId c = 0; c < grid.cell_count(); ++c) {
        elevation[c] = simulation.elevation_km(c);
    }
    return sculpted_relief(grid, elevation, radius_m, relief_m, sea_level_m);
}

Relief sculpted_relief(const geodesic::Grid& grid, std::span<const double> elevation,
                       double radius_m, double relief_m, double sea_level_m) {
    WS_ASSERT(elevation.size() == grid.cell_count(), "one elevation per cell");
    const std::size_t cells = grid.cell_count();
    const auto [low, high] = std::ranges::minmax_element(elevation);
    const double lowest = cells == 0 ? 0.0 : *low;
    const double highest = cells == 0 ? 0.0 : *high;
    const double metres_per_km = relief_m / canonical_peak_km;
    const double cell_angle = std::sqrt(4.0 * std::numbers::pi / static_cast<double>(cells));
    const double sea_km = sea_level_m / metres_per_km;
    const std::vector<double> levels = contour_levels(sea_km, lowest, highest);
    const std::size_t step = std::max<std::size_t>(1, cells / checked_cells);
    // Each contour lifts the ground by half the gaps either side of it, so the ground passes
    // through the contour's level there; below every contour it stands half a gap down.
    const auto gap_below = [&](std::size_t k) {
        if (k > 0) {
            return levels[k] - levels[k - 1];
        }
        return levels.size() > 1 ? levels[1] - levels[0] : 0.0;
    };
    const auto gap_above = [&](std::size_t k) {
        return k + 1 < levels.size() ? levels[k + 1] - levels[k] : gap_below(k);
    };

    Relief relief;
    double floor_km = levels.empty() ? 0.5 * (lowest + highest) : levels[0] - (0.5 * gap_below(0));
    std::size_t agree = 0;
    std::size_t checked = 0;
    for (std::size_t k = 0; k < levels.size(); ++k) {
        const double height_km = 0.5 * (gap_below(k) + gap_above(k));
        ++relief.levels;
        Level found = sculpt_level(grid, elevation, levels[k], height_km, cell_angle, radius_m,
                                   metres_per_km, relief_m, relief);
        const Residue residue = residue_at(grid, elevation, levels[k], found, step);
        const int constant = residue.values.empty() ? 0 : residue.most_common();
        floor_km += static_cast<double>(constant) * height_km;
        agree += static_cast<std::size_t>(std::ranges::count(residue.values, constant));
        checked += residue.values.size();
        for (model::Uplift& u : found.uplifts) {
            relief.uplifts.push_back(std::move(u));
        }
    }
    relief.base_height_m = floor_km * metres_per_km;
    relief.fidelity =
        checked == 0 ? 1.0 : static_cast<double>(agree) / static_cast<double>(checked);
    const double straying = stray_intervals * relief_interval_km;
    relief.lowest_m = (lowest - straying) * metres_per_km;
    relief.highest_m = (highest + straying) * metres_per_km;
    relief.cell_m = cell_angle * radius_m;
    log::info(channel(),
              "relief from {:.2f} to {:.2f} km: {} levels, {} uplifts of {} vertices, {} loops "
              "dropped, {} left unsmoothed, {:.4f} of checked cells faithful",
              lowest, highest, relief.levels, relief.uplifts.size(), relief.vertices,
              relief.dropped_loops, relief.unsmoothed_loops, relief.fidelity);
    return relief;
}

} // namespace ws::world
