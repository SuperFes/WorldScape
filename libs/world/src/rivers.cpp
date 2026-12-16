#include <ws/world/rivers.hpp>

#include "octaves.hpp"

#include <ws/climate/climate.hpp>
#include <ws/core/assert.hpp>
#include <ws/core/parallel.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/geodesic/contours.hpp>
#include <ws/hydrology/drainage.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/model/surface_loop.hpp>
#include <ws/model/surface_path.hpp>
#include <ws/world/meander.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
#include <optional>
#include <utility>

namespace ws::world {

using dmath::Vec3;
using geodesic::CellId;

namespace {

constexpr double canonical_radius_m = climate::canonical_radius_km * 1000.0;

// A river's bed slope where `q` cubic metres a second flow: steepness * q^-concavity, the
// profile rivers wear toward, concave because more water carries its load down gentler slopes.
constexpr double steepness = 0.03;
constexpr double concavity = 0.45;
// Channels `channel_width` * q^0.5 metres wide and `channel_depth` * q^0.4 deep, as rivers on
// Earth are (Leopold and Maddock).
constexpr double channel_width = 4.0;
constexpr double channel_depth = 0.3;
// Narrowest a valley floor lies to either side, in half channel widths.
constexpr double floodplain_channels = 3.0;
// Beyond the farthest its channel meanders, the floodplain reaches this many half channel
// widths, and the channel strays no closer to its edge than this many.
constexpr double floodplain_margin = 1.5;
constexpr double bank_margin = 1.25;
// Meanders repeat every 11 channel widths down the valley, as they do on Earth (Leopold and
// Wolman).
constexpr double meander_widths = 11.0;
// How far meanders turn from the axis: from `straightest` where the river runs steep, to
// `windiest` where it runs gentle, measured against the slope below which rivers on Earth
// meander rather than braid, 0.012 q^-0.44 (Leopold and Wolman). Between `windy_slopes` and
// `straight_slopes` of that slope the angle falls from one to the other.
constexpr double straightest = 0.25;
constexpr double windiest = 1.1;
constexpr double windy_slopes = 0.3;
constexpr double straight_slopes = 5.0;
// Axis bends no tighter than this many times the farthest the channel meanders, so its
// meanders never fold over across a bend.
constexpr double axis_smoothing_reaches = 2.0;
constexpr double tightest_turn = 0.6;
// A channel's course kept to within this fraction of its width, or half a leaf.
constexpr double channel_tolerance = 0.02;
// Steepest a valley wall stands, where loose ground still lies: tan 40 degrees.
constexpr double steepest_wall = 0.8390996311772800;
// Rounds of corner cutting smoothing a river's course through its cells.
constexpr int smoothing_rounds = 2;
// Grids rivers are drained over, from the coarsest to the finest.
constexpr std::uint64_t min_cells = 12;
constexpr std::uint64_t max_cells = 10'000'000;
// Rounds widening the search for the ground beside a valley as its walls widen.
constexpr int wall_rounds = 4;
// How closely the ground a valley's walls must climb past is found, in canonical metres, and
// about how many cells the ground is made ready for together while finding it.
constexpr double crest_tolerance = 64.0;
constexpr std::uint64_t cells_per_patch = 256;
// An abandoned channel silts up into a bowl as it ages: by the oldest the floodplain shows it has
// all but filled, its banks built in by this fraction of its width. Water stands in it until it
// is this old, its bed painted out to this many times the bowl's half width, frayed as a
// riverbed's is.
constexpr double oxbow_narrowing = 0.4;
constexpr double still_water_age = 0.5;
constexpr double water_widths = 1.0;

// A river at one point of its course, in world metres.
struct Station {
    Vec3 direction;
    double bed_radius = 0.0;
    double channel = 0.0; // half the channel's width
    double depth = 0.0;
    // Meanders: how far they turn, how often, and the farthest they stray.
    double angle = 0.0;
    double wavelength = 1.0;
    double reach = 0.0;
    double floor = 0.0;
    // How high detail may raise the ground across the bed.
    double detail = 0.0;
};

Station between(const Station& a, const Station& b, double t) {
    const auto mix = [t](double x, double y) { return x + (t * (y - x)); };
    return {.direction = dmath::normalized((a.direction * (1.0 - t)) + (b.direction * t)),
            .bed_radius = mix(a.bed_radius, b.bed_radius),
            .channel = mix(a.channel, b.channel),
            .depth = mix(a.depth, b.depth),
            .angle = mix(a.angle, b.angle),
            .wavelength = mix(a.wavelength, b.wavelength),
            .reach = mix(a.reach, b.reach),
            .floor = mix(a.floor, b.floor),
            .detail = mix(a.detail, b.detail)};
}

// Chaikin's corner cutting, keeping the ends where they are.
std::vector<Station> smoothed(std::vector<Station> course) {
    for (int round = 0; round < smoothing_rounds && course.size() > 2; ++round) {
        std::vector<Station> next;
        next.reserve((2 * course.size()));
        next.push_back(course.front());
        for (std::size_t i = 0; i + 1 < course.size(); ++i) {
            if (i > 0) {
                next.push_back(between(course[i], course[i + 1], 0.25));
            }
            if (i + 2 < course.size()) {
                next.push_back(between(course[i], course[i + 1], 0.75));
            }
        }
        next.push_back(course.back());
        course = std::move(next);
    }
    return course;
}

// How far a river's meanders turn from its axis where its bed falls `slope` and `q` cubic metres
// a second flow, both on an Earth-sized planet.
double meander_angle(double slope, double q) {
    const double meandering = 0.012 * dmath::pow(q, -0.44);
    const double ratio = std::max(slope, 1e-12) / meandering;
    const double t = std::clamp(
        dmath::log(ratio / windy_slopes) / dmath::log(straight_slopes / windy_slopes), 0.0, 1.0);
    const double straight = t * t * (3.0 - (2.0 * t));
    return windiest + (straight * (straightest - windiest));
}

// The course's axis smoothed over twice the farthest its meanders stray at each point, its ends
// kept where they are: no point smoothed over more than a third of its distance to the nearer.
std::vector<Station> smoothed_axis(std::vector<Station> course, double radius) {
    const std::size_t m = course.size();
    if (m < 3) {
        return course;
    }
    std::vector<double> along(m, 0.0);
    for (std::size_t i = 1; i < m; ++i) {
        along[i] = along[i - 1] +
                   (model::angle_between(course[i - 1].direction, course[i].direction) * radius);
    }
    std::vector<Vec3> axis(m);
    for (std::size_t i = 0; i < m; ++i) {
        const double sigma = std::min(axis_smoothing_reaches * course[i].reach,
                                      std::min(along[i], along[m - 1] - along[i]) / 3.0);
        if (!(sigma > 0.0)) {
            axis[i] = course[i].direction;
            continue;
        }
        Vec3 sum{};
        for (std::size_t j = 0; j < m; ++j) {
            const double d = (along[j] - along[i]) / sigma;
            if (std::abs(d) <= 3.0) {
                sum = sum + (course[j].direction * dmath::exp(-0.5 * d * d));
            }
        }
        axis[i] = dmath::normalized(sum);
    }
    for (std::size_t i = 0; i < m; ++i) {
        course[i].direction = axis[i];
    }
    return course;
}

// A course's axis as a frame meanders are laid out in: distance along it, and to its left.
class Axis {
public:
    Axis(std::vector<Station> stations, double radius)
        : stations_(std::move(stations)), radius_(radius), along_(stations_.size(), 0.0),
          left_(stations_.size()), turn_(stations_.size(), 0.0) {
        const std::size_t m = stations_.size();
        for (std::size_t i = 1; i < m; ++i) {
            along_[i] = along_[i - 1] +
                        (model::angle_between(stations_[i - 1].direction, stations_[i].direction) *
                         radius_);
        }
        for (std::size_t i = 0; i < m; ++i) {
            const Vec3& p = stations_[i].direction;
            const Vec3& before = stations_[i == 0 ? 0 : i - 1].direction;
            const Vec3& after = stations_[std::min(i + 1, m - 1)].direction;
            left_[i] = dmath::normalized(dmath::cross(p, flat(after - before, p)));
            if (i > 0 && i + 1 < m) {
                // Curvature: the turn between the arcs either side over their mean length.
                const Vec3 in = flat(p - before, p);
                const Vec3 out = flat(after - p, p);
                const double turn = dmath::abs(
                    dmath::atan2(dmath::dot(dmath::cross(in, out), p), dmath::dot(in, out)));
                turn_[i] = turn / (0.5 * (along_[i + 1] - along_[i - 1]));
            }
        }
    }

    [[nodiscard]] double length() const noexcept { return along_.back(); }
    [[nodiscard]] std::span<const Station> stations() const noexcept { return stations_; }
    [[nodiscard]] double along(std::size_t i) const noexcept { return along_[i]; }
    // The sharpest the axis turns at or next to station i, in radians per metre.
    [[nodiscard]] double curvature(std::size_t i) const noexcept {
        const std::size_t last = turn_.size() - 1;
        return std::max({turn_[i], turn_[i == 0 ? 0 : i - 1], turn_[std::min(i + 1, last)]});
    }

    // The station `x` along the axis, interpolated, and the point `y` to the left of it.
    [[nodiscard]] Station at(double x, double y) const {
        const std::size_t m = stations_.size();
        const auto after = std::ranges::upper_bound(along_, x);
        const std::size_t b =
            std::clamp<std::size_t>(static_cast<std::size_t>(after - along_.begin()), 1, m - 1);
        const std::size_t a = b - 1;
        const double span = along_[b] - along_[a];
        const double t = span > 0.0 ? std::clamp((x - along_[a]) / span, 0.0, 1.0) : 0.0;
        Station s = between(stations_[a], stations_[b], t);
        const Vec3 left = flat((left_[a] * (1.0 - t)) + (left_[b] * t), s.direction);
        const dmath::SinCos turn = dmath::sincos(y / radius_);
        s.direction =
            dmath::normalized((s.direction * turn.cos) + (dmath::normalized(left) * turn.sin));
        return s;
    }

private:
    // `v` with its part along unit vector `p` removed.
    static Vec3 flat(const Vec3& v, const Vec3& p) { return v - (p * dmath::dot(v, p)); }

    std::vector<Station> stations_;
    double radius_;
    std::vector<double> along_;
    std::vector<Vec3> left_;
    std::vector<double> turn_;
};

// The highest of `top` over the cells within `angle` of the centre of `from`, reached through
// neighbours.
class Neighbourhood {
public:
    explicit Neighbourhood(const geodesic::Grid& grid)
        : grid_(&grid), seen_(grid.cell_count(), 0) {}

    double highest(CellId from, double angle, std::span<const double> top) {
        ++stamp_;
        const Vec3 centre = grid_->centre(from);
        double best = top[from];
        open_.assign(1, from);
        seen_[from] = stamp_;
        while (!open_.empty()) {
            const CellId c = open_.back();
            open_.pop_back();
            best = std::max(best, top[c]);
            for (const CellId n : grid_->neighbours(c)) {
                if (seen_[n] != stamp_ && model::angle_between(centre, grid_->centre(n)) <= angle) {
                    seen_[n] = stamp_;
                    open_.push_back(n);
                }
            }
        }
        return best;
    }

private:
    const geodesic::Grid* grid_;
    std::vector<std::uint32_t> seen_;
    std::vector<CellId> open_;
    std::uint32_t stamp_ = 0;
};

// Carves the rivers one at a time, larger first, so a branch knows the bed and channel of the
// river it joins.
class Carver {
public:
    Carver(const RiverGround& ground, const hydrology::Drainage& drainage,
           const RiverPlanet& planet)
        : grid_(*ground.grid), drainage_(drainage), planet_(planet),
          // Relief and channel sizes scale with the relief: a planet whose mountains stand an
          // eighth as tall has channels an eighth as wide and deep.
          scale_(planet.metres_per_km / 1000.0),
          bed_(grid_.cell_count(), std::numeric_limits<double>::quiet_NaN()),
          joint_(grid_.cell_count()), joined_(grid_.cell_count(), 0), cell_reach_(reaches(grid_)),
          widest_cell_(std::ranges::max(cell_reach_)), ceiling_(ceilings(ground.cut_into, planet)),
          beside_(grid_), meander_seed_(dmath::derive(planet.seed, "rivers.meanders")) {}

    void carve(const std::vector<CellId>& cells, std::size_t k, RiverValleys& out) {
        grade(cells);
        const Axis axis(smoothed_axis(smoothed(stations(cells)), planet_.radius_m),
                        planet_.radius_m);
        const Channel channel = meander_channel(axis, k);
        mark_joints(cells, axis, channel);
        emit(axis.stations(), channel.stations, k, out);
        emit_oxbows(axis, channel.oxbows, k, out);
    }

private:
    struct Channel {
        std::vector<Station> stations;
        // How far down the axis each lies.
        std::vector<double> x;
        // In the axis's frame.
        std::vector<Oxbow> oxbows;
    };

    // Heights above the radius in world metres.
    [[nodiscard]] double world_height(double km) const {
        return planet_.sea_level_m + (km * planet_.metres_per_km);
    }

    // How high detail may raise ground at a height.
    [[nodiscard]] double detail_at(double height) const {
        double raised = 0.0;
        for (const DetailLayer& layer : planet_.detail) {
            raised += layer.amplitude_m * model::ramp_scale(layer.ramp, height);
        }
        return raised;
    }

    // The river's bed in canonical metres above the sea, graded down to where it ends.
    void grade(const std::vector<CellId>& cells) {
        const std::size_t m = cells.size();
        const CellId end = cells[m - 1];
        if (std::isnan(bed_[end])) {
            // Rivers wear down to the sea, not below it: where one meets the sea its bed lies a
            // channel's depth under the water, however deep the sea floor beyond.
            const double q = drainage_.discharge[cells[m - 2]];
            bed_[end] =
                std::max(drainage_.surface_km[end] * 1000.0, -channel_depth * dmath::pow(q, 0.4));
        }
        for (std::size_t i = m - 1; i-- > 0;) {
            const CellId c = cells[i];
            const double q = drainage_.discharge[c];
            const double run = model::angle_between(grid_.centre(c), grid_.centre(cells[i + 1])) *
                               canonical_radius_m;
            const double profile =
                bed_[cells[i + 1]] + (steepness * dmath::pow(q, -concavity) * run);
            const double ceiling =
                (drainage_.surface_km[c] * 1000.0) - (channel_depth * dmath::pow(q, 0.4));
            bed_[c] = std::min(profile, ceiling);
        }
    }

    [[nodiscard]] std::vector<Station> stations(const std::vector<CellId>& cells) {
        const std::size_t m = cells.size();
        std::vector<Station> course(m);
        for (std::size_t i = 0; i < m; ++i) {
            const CellId c = cells[i];
            // Where it ends it carries what it brought, not what it joins.
            const std::size_t from = std::min(i, m - 2);
            const double q = drainage_.discharge[cells[from]];
            const double run =
                model::angle_between(grid_.centre(cells[from]), grid_.centre(cells[from + 1])) *
                canonical_radius_m;
            const double slope = (bed_[cells[from]] - bed_[cells[from + 1]]) / run;
            Station& s = course[i];
            s.direction = joined_[c] != 0 && i == m - 1 ? joint_[c] : grid_.centre(c);
            s.bed_radius = planet_.radius_m + world_height(bed_[c] / 1000.0);
            s.channel = 0.5 * channel_width * dmath::sqrt(q) * scale_;
            s.depth = channel_depth * dmath::pow(q, 0.4) * scale_;
            s.angle = meander_angle(slope, q);
            s.wavelength = meander_widths * 2.0 * s.channel;
            s.reach = meander_reach(s.wavelength, s.angle);
            s.floor = std::max(floodplain_channels * s.channel,
                               s.reach + (floodplain_margin * s.channel));
            // The floodplain lies a channel's depth above the bed.
            const double plain = s.bed_radius + s.depth - planet_.radius_m;
            s.detail = detail_at(plain);
        }
        return course;
    }

    [[nodiscard]] Channel meander_channel(const Axis& axis, std::size_t k) const {
        const std::span<const Station> stations = axis.stations();
        // The channel meanders across the floodplain, never nearer its edge than its banks
        // allow nor so far the axis's bends fold it over.
        std::vector<MeanderStation> bends;
        bends.reserve(stations.size());
        for (std::size_t i = 0; i < stations.size(); ++i) {
            const Station& s = stations[i];
            const double curvature = axis.curvature(i);
            double limit = s.floor - (bank_margin * s.channel);
            if (curvature > 0.0) {
                limit = std::min(limit, tightest_turn / curvature);
            }
            bends.push_back({.x = axis.along(i),
                             .wavelength = s.wavelength,
                             .angle = s.angle,
                             .limit = std::max(limit, 0.0),
                             .width = 2.0 * s.channel});
        }
        Meanders meanders = meander(bends, axis.length(), dmath::hash(meander_seed_, k));
        const std::vector<MeanderPoint>& wander = meanders.course;
        std::vector<Station> channel;
        channel.reserve(wander.size());
        for (const MeanderPoint& p : wander) {
            Station s = axis.at(p.x, p.y);
            // Never uphill, where a bend turns back up the valley.
            if (!channel.empty()) {
                s.bed_radius = std::min(s.bed_radius, channel.back().bed_radius);
            }
            channel.push_back(s);
        }
        Channel kept;
        for (const std::size_t i : simplified(channel)) {
            kept.stations.push_back(channel[i]);
            kept.x.push_back(wander[i].x);
        }
        kept.oxbows = std::move(meanders.oxbows);
        return kept;
    }

    // The stations of a course worth keeping: within a small part of its width, or half a leaf.
    [[nodiscard]] std::vector<std::size_t> simplified(std::span<const Station> course) const {
        double narrowest = course.front().channel;
        std::vector<Vec3> points;
        points.reserve(course.size());
        for (const Station& s : course) {
            narrowest = std::min(narrowest, s.channel);
            points.push_back(s.direction);
        }
        const double tolerance =
            std::max(0.5 * planet_.leaf_size_m, channel_tolerance * 2.0 * narrowest) /
            planet_.radius_m;
        return geodesic::simplify_path(points, tolerance);
    }

    void mark_joints(const std::vector<CellId>& cells, const Axis& axis, const Channel& channel) {
        const std::span<const Station> stations = axis.stations();
        const std::size_t m = cells.size();
        // Where the channel passes each of the river's own cells, at a vertex of its course, so
        // a branch joining there meets the channel, not the axis.
        std::size_t from = 0;
        for (std::size_t i = 0; i + 1 < m; ++i) {
            const Vec3 centre = grid_.centre(cells[i]);
            std::size_t nearest = 0;
            double best = std::numbers::pi;
            for (std::size_t j = 0; j < stations.size(); ++j) {
                const double a = model::angle_between(centre, stations[j].direction);
                if (a < best) {
                    best = a;
                    nearest = j;
                }
            }
            const double x = axis.along(nearest);
            while (from + 1 < channel.x.size() && channel.x[from] < x) {
                ++from;
            }
            joint_[cells[i]] = channel.stations[from].direction;
            joined_[cells[i]] = 1;
        }
    }

    // How far each cell of the grid reaches from its centre: no farther than its farthest
    // neighbour's centre, the cells being the regions nearer their centres than any other's.
    [[nodiscard]] static std::vector<double> reaches(const geodesic::Grid& grid) {
        std::vector<double> reach(grid.cell_count(), 0.0);
        for (CellId c = 0; c < grid.cell_count(); ++c) {
            for (const CellId e : grid.neighbours(c)) {
                reach[c] = std::max(reach[c], model::angle_between(grid.centre(c), grid.centre(e)));
            }
        }
        return reach;
    }

    // The highest the ground made by `cut_into` can lie across each cell, a cell reaching no
    // farther from its centre than its farthest neighbour's centre. The ground is made ready for
    // a patch of cells at a time, those within a few cells of the first not yet in a patch.
    [[nodiscard]] std::vector<double> ceilings(std::span<const model::Operation> cut_into,
                                               const RiverPlanet& planet) {
        const std::size_t n = grid_.cell_count();
        const model::Interval radii{.lo = planet.radius_m - planet.band_m,
                                    .hi = planet.radius_m + planet.band_m};
        const double tolerance = crest_tolerance * scale_;
        const std::vector<double>& reach = cell_reach_;
        const model::Evaluator whole(
            cut_into, model::Sector{.axis = {.z = 1.0}, .cone = std::numbers::pi, .radii = radii},
            planet.leaf_size_m);
        const double patch = 0.5 * dmath::sqrt(static_cast<double>(cells_per_patch)) * widest_cell_;
        struct Patch {
            model::Sector region;
            std::vector<CellId> cells;
        };
        std::vector<Patch> patches;
        std::vector<std::uint8_t> taken(n, 0);
        std::vector<CellId> open;
        for (CellId first = 0; first < n; ++first) {
            if (taken[first] != 0) {
                continue;
            }
            Patch& p = patches.emplace_back(Patch{
                .region = {.axis = grid_.centre(first), .cone = 0.0, .radii = radii}, .cells = {}});
            open.assign(1, first);
            taken[first] = 1;
            while (!open.empty()) {
                const CellId c = open.back();
                open.pop_back();
                p.cells.push_back(c);
                p.region.cone = std::max(
                    p.region.cone, model::angle_between(p.region.axis, grid_.centre(c)) + reach[c]);
                for (const CellId e : grid_.neighbours(c)) {
                    if (taken[e] == 0 &&
                        model::angle_between(p.region.axis, grid_.centre(e)) <= patch) {
                        taken[e] = 1;
                        open.push_back(e);
                    }
                }
            }
        }
        // Each cell's ceiling is its own whatever order they are found in.
        std::vector<double> top(n, radii.hi);
        const Status found = parallel_for(patches.size(), 0, "rivers", [&](std::size_t i) {
            const Patch& p = patches[i];
            const model::Evaluator ground = whole.within(p.region);
            // No cell's ground lies above its patch's.
            const model::Interval below{.lo = radii.lo, .hi = ground.clear_above(tolerance)};
            for (const CellId c : p.cells) {
                top[c] = ground
                             .within(model::Sector{
                                 .axis = grid_.centre(c), .cone = reach[c], .radii = below})
                             .clear_above(tolerance);
            }
            return Status{};
        });
        WS_ASSERT(found.has_value(), "finding ceilings never fails");
        return top;
    }

    // The highest the ground the valleys cut into can lie anywhere within `angle` of a direction.
    [[nodiscard]] double crest(const Vec3& direction, double angle) {
        const CellId from = grid_.nearest(direction);
        // Every cell reaching into the cap has its centre within its own reach of it.
        const double around =
            angle + model::angle_between(direction, grid_.centre(from)) + widest_cell_;
        return beside_.highest(from, around, ceiling_);
    }

    // Raises each section's walls past the highest ground they could meet, and gives the width
    // they need. A wall stands no steeper than the steepest where it can, widening as it climbs;
    // the ground is searched wherever the arcs either side of a station reach, so wherever a
    // valley ends at its width the ground beside lies no higher than its walls.
    [[nodiscard]] std::vector<double> walls(std::span<const Station> stations,
                                            std::span<model::ValleySection> sections) {
        const std::size_t m = stations.size();
        std::vector<double> gap(m, 0.0);
        for (std::size_t i = 0; i + 1 < m; ++i) {
            const double d = model::angle_between(stations[i].direction, stations[i + 1].direction);
            gap[i] = std::max(gap[i], d);
            gap[i + 1] = d;
        }
        std::vector<double> widths(m);
        for (std::size_t i = 0; i < m; ++i) {
            const Station& s = stations[i];
            model::ValleySection& section = sections[i];
            widths[i] = s.floor + s.channel;
            for (int round = 0; round < wall_rounds; ++round) {
                const double top = crest(s.direction, (widths[i] / planet_.radius_m) + gap[i]);
                if (!(top - section.bed_radius > section.rise)) {
                    break;
                }
                section.rise = top - section.bed_radius;
                widths[i] = s.floor + std::max(2.0 * section.rise / steepest_wall, s.channel);
            }
        }
        // Each arc's walls reach as wide as the wider of its ends: both ends climb past what
        // either could meet.
        for (std::size_t i = 0; i < m; ++i) {
            const double widest =
                std::max({widths[i], widths[i == 0 ? 0 : i - 1], widths[std::min(i + 1, m - 1)]});
            if (widest > widths[i]) {
                const double top =
                    crest(stations[i].direction, (widest / planet_.radius_m) + gap[i]);
                sections[i].rise = std::max(sections[i].rise, top - sections[i].bed_radius);
            }
        }
        return widths;
    }

    void emit(std::span<const Station> stations, std::span<const Station> channel, std::size_t k,
              RiverValleys& out) {
        std::vector<model::SurfacePath::Vertex> valley_vertices;
        std::vector<model::ValleySection> sections;
        valley_vertices.reserve(stations.size());
        sections.reserve(stations.size());
        double top_radius = 0.0;
        double plain = std::numeric_limits<double>::infinity();
        for (const Station& s : stations) {
            plain = std::min(plain, s.bed_radius + s.depth);
            sections.push_back({.bed_radius = plain, .floor = s.floor, .rise = 0.0});
        }
        const std::vector<double> widths = walls(stations, sections);
        for (std::size_t i = 0; i < stations.size(); ++i) {
            valley_vertices.push_back({.direction = stations[i].direction, .width = widths[i]});
            top_radius = std::max(top_radius, sections[i].bed_radius + sections[i].rise);
        }
        std::vector<model::SurfacePath::Vertex> channel_vertices;
        std::vector<model::SurfacePath::Vertex> bed_vertices;
        std::vector<model::ValleySection> channel_sections;
        channel_vertices.reserve(channel.size());
        bed_vertices.reserve(channel.size());
        channel_sections.reserve(channel.size());
        double channel_top = 0.0;
        double widest_channel = 0.0;
        for (const Station& s : channel) {
            bed_vertices.push_back({.direction = s.direction, .width = 2.0 * s.channel});
            // The channel's walls climb out to the floodplain and past whatever detail rises
            // across it.
            const double rise = s.depth + s.detail;
            channel_vertices.push_back(
                {.direction = s.direction, .width = s.channel + (2.0 * rise / steepest_wall)});
            channel_sections.push_back(
                {.bed_radius = s.bed_radius, .floor = s.channel, .rise = rise});
            channel_top = std::max(channel_top, s.bed_radius + rise);
            widest_channel = std::max(widest_channel, s.channel);
        }
        auto valley_course = model::SurfacePath::create(std::move(valley_vertices));
        auto channel_course = model::SurfacePath::create(std::move(channel_vertices));
        auto bed_course = model::SurfacePath::create(std::move(bed_vertices));
        if (!valley_course || !channel_course || !bed_course) {
            return;
        }
        out.vertices += sections.size();
        out.channel_vertices += channel_sections.size();
        out.valleys.push_back(model::Valley{
            .course = std::make_shared<const model::SurfacePath>(std::move(*valley_course)),
            .sections =
                std::make_shared<const std::vector<model::ValleySection>>(std::move(sections)),
            .reference_radius = planet_.radius_m,
            .top_radius = top_radius + 1.0});
        out.channels.push_back(model::Valley{
            .course = std::make_shared<const model::SurfacePath>(std::move(*channel_course)),
            .sections = std::make_shared<const std::vector<model::ValleySection>>(
                std::move(channel_sections)),
            .reference_radius = planet_.radius_m,
            .top_radius = channel_top + 1.0});
        const double wavelength = 8.0 * widest_channel;
        out.beds.push_back(model::SurfacePaint{
            .loop = nullptr,
            .course = std::make_shared<const model::SurfacePath>(std::move(*bed_course)),
            .material = planet_.bed_material,
            .depth = planet_.bed_depth_m,
            .reference_radius = planet_.radius_m,
            .band = planet_.band_m,
            .seed = dmath::hash(planet_.seed, k),
            .wavelength = wavelength,
            .octaves = detail::octaves_to_leaf(wavelength, planet_.leaf_size_m)});
    }

    // Each oxbow pressed into the floodplain as a bowl along the old channel, shallower and
    // narrower the older it is, its ends rounded off where sediment plugged them; where water
    // still stands its bed is painted.
    void emit_oxbows(const Axis& axis, std::span<const Oxbow> oxbows, std::size_t k,
                     RiverValleys& out) const {
        for (std::size_t j = 0; j < oxbows.size(); ++j) {
            const Oxbow& oxbow = oxbows[j];
            std::vector<Station> loop;
            loop.reserve(oxbow.points.size());
            for (const MeanderPoint& p : oxbow.points) {
                loop.push_back(axis.at(p.x, p.y));
            }
            const double open = 1.0 - oxbow.age;
            const double narrowing = 1.0 - (oxbow_narrowing * oxbow.age);
            std::vector<model::SurfacePath::Vertex> vertices;
            std::vector<model::SurfacePath::Vertex> bed_vertices;
            std::vector<model::HollowSection> sections;
            for (const std::size_t i : simplified(loop)) {
                const Station& s = loop[i];
                const double half = s.channel * narrowing;
                vertices.push_back({.direction = s.direction, .width = half});
                sections.push_back({.depth = open * s.depth, .floor = 0.0});
                bed_vertices.push_back({.direction = s.direction, .width = water_widths * half});
            }
            const std::size_t count = sections.size();
            auto course = model::SurfacePath::create(std::move(vertices));
            if (!course) {
                continue;
            }
            out.oxbow_vertices += count;
            out.oxbows.push_back(model::Hollow{
                .course = std::make_shared<const model::SurfacePath>(std::move(*course)),
                .sections =
                    std::make_shared<const std::vector<model::HollowSection>>(std::move(sections)),
                .reference_radius = planet_.radius_m,
                .band = planet_.band_m});
            if (oxbow.age >= still_water_age) {
                continue;
            }
            auto bed_course = model::SurfacePath::create(std::move(bed_vertices));
            if (!bed_course) {
                continue;
            }
            const double wavelength = 8.0 * bed_course->max_width();
            out.lakebeds.push_back(model::SurfacePaint{
                .loop = nullptr,
                .course = std::make_shared<const model::SurfacePath>(std::move(*bed_course)),
                .material = planet_.lake_material,
                .depth = planet_.bed_depth_m,
                .reference_radius = planet_.radius_m,
                .band = planet_.band_m,
                .seed = dmath::hash(planet_.seed, k, j),
                .wavelength = wavelength,
                .octaves = detail::octaves_to_leaf(wavelength, planet_.leaf_size_m)});
        }
    }

    const geodesic::Grid& grid_;
    const hydrology::Drainage& drainage_;
    const RiverPlanet& planet_;
    double scale_;
    std::vector<double> bed_;
    // Where each river's channel passes its cells, for the branches that join it there.
    std::vector<Vec3> joint_;
    std::vector<std::uint8_t> joined_;
    // How far each cell reaches from its centre, and the farthest any does; across each cell,
    // the highest the ground the valleys cut into can lie.
    std::vector<double> cell_reach_;
    double widest_cell_;
    std::vector<double> ceiling_;
    Neighbourhood beside_;
    std::uint64_t meander_seed_;
};

} // namespace

Status validate(const RiverSettings& settings) {
    if (settings.cells < min_cells || settings.cells > max_cells ||
        !std::isfinite(settings.min_discharge_m3s) || !(settings.min_discharge_m3s > 0.0)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("rivers need {} to {} cells and a positive discharge, not "
                                      "{} cells and {} m3/s",
                                      min_cells, max_cells, settings.cells,
                                      settings.min_discharge_m3s));
    }
    return {};
}

RiverValleys river_valleys(const RiverGround& ground, const RiverSettings& settings,
                           const RiverPlanet& planet) {
    const hydrology::Drainage drainage =
        hydrology::drain(*ground.grid, ground.height_km, ground.runoff_mm);
    const std::vector<hydrology::River> found =
        hydrology::rivers(*ground.grid, drainage, settings.min_discharge_m3s);
    Carver carver(ground, drainage, planet);
    RiverValleys out;
    for (std::size_t k = 0; k < found.size(); ++k) {
        carver.carve(found[k].cells, k, out);
    }
    return out;
}

} // namespace ws::world
