#include <ws/world/rivers.hpp>

#include "octaves.hpp"

#include <ws/climate/climate.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/hydrology/drainage.hpp>
#include <ws/model/surface_loop.hpp>
#include <ws/model/surface_path.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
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
// A valley floor's width in channel widths: the channel and the floodplain it wanders across.
constexpr double floodplain_channels = 3.0;
// Steepest a valley wall stands, where loose ground still lies: tan 40 degrees.
constexpr double steepest_wall = 0.8390996311772800;
// Rounds of corner cutting smoothing a river's course through its cells.
constexpr int smoothing_rounds = 2;
// Grids rivers are drained over, from the coarsest to the finest.
constexpr std::uint64_t min_cells = 12;
constexpr std::uint64_t max_cells = 10'000'000;
// Rounds widening the search for the ground beside a valley as its walls widen.
constexpr int wall_rounds = 4;

// A river at one point of its course, in world metres.
struct Station {
    Vec3 direction;
    double bed_radius = 0.0;
    double channel = 0.0; // half the channel's width
    double floor = 0.0;
    double rise = 0.0;
    double width = 0.0;
    // How high detail may raise the ground across the bed.
    double detail = 0.0;
};

Station between(const Station& a, const Station& b, double t) {
    const auto mix = [t](double x, double y) { return x + (t * (y - x)); };
    return {.direction = dmath::normalized((a.direction * (1.0 - t)) + (b.direction * t)),
            .bed_radius = mix(a.bed_radius, b.bed_radius),
            .channel = mix(a.channel, b.channel),
            .floor = mix(a.floor, b.floor),
            .rise = mix(a.rise, b.rise),
            .width = mix(a.width, b.width),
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
    const geodesic::Grid& grid = *ground.grid;
    const std::size_t n = grid.cell_count();
    const hydrology::Drainage drainage = hydrology::drain(grid, ground.height_km, ground.runoff_mm);
    const std::vector<hydrology::River> found =
        hydrology::rivers(grid, drainage, settings.min_discharge_m3s);

    // Heights above the radius in world metres, and how high detail may raise ground there.
    const double sea = planet.sea_level_m;
    const auto world_height = [&](double km) { return sea + (km * planet.metres_per_km); };
    std::vector<double> top(n);
    for (CellId c = 0; c < n; ++c) {
        top[c] = world_height(ground.height_km[c]);
    }
    const auto detail_at = [&](double height) {
        double raised = 0.0;
        for (const DetailLayer& layer : planet.detail) {
            raised += layer.amplitude_m * model::ramp_scale(layer.ramp, height);
        }
        return raised;
    };
    // Relief and channel sizes scale with the relief: a planet whose mountains stand an eighth
    // as tall has channels an eighth as wide and deep.
    const double scale = planet.metres_per_km / 1000.0;
    const double cell_angle = dmath::sqrt(4.0 * std::numbers::pi / static_cast<double>(n));

    // Each river's bed in canonical metres above the sea, larger rivers first so a branch knows
    // the bed where it joins.
    std::vector<double> bed(n, std::numeric_limits<double>::quiet_NaN());
    Neighbourhood beside(grid);
    RiverValleys out;
    for (std::size_t k = 0; k < found.size(); ++k) {
        const std::vector<CellId>& cells = found[k].cells;
        const std::size_t m = cells.size();
        const CellId end = cells[m - 1];
        if (std::isnan(bed[end])) {
            // Rivers wear down to the sea, not below it: where one meets the sea its bed lies a
            // channel's depth under the water, however deep the sea floor beyond.
            const double q = drainage.discharge[cells[m - 2]];
            bed[end] =
                std::max(drainage.surface_km[end] * 1000.0, -channel_depth * dmath::pow(q, 0.4));
        }
        for (std::size_t i = m - 1; i-- > 0;) {
            const CellId c = cells[i];
            const double q = drainage.discharge[c];
            const double run = model::angle_between(grid.centre(c), grid.centre(cells[i + 1])) *
                               canonical_radius_m;
            const double profile =
                bed[cells[i + 1]] + (steepness * dmath::pow(q, -concavity) * run);
            const double ceiling =
                (drainage.surface_km[c] * 1000.0) - (channel_depth * dmath::pow(q, 0.4));
            bed[c] = std::min(profile, ceiling);
        }

        std::vector<Station> course(m);
        for (std::size_t i = 0; i < m; ++i) {
            const CellId c = cells[i];
            // Where it ends it carries what it brought, not what it joins.
            const double q = drainage.discharge[cells[std::min(i, m - 2)]];
            Station& s = course[i];
            s.direction = grid.centre(c);
            s.bed_radius = planet.radius_m + world_height(bed[c] / 1000.0);
            s.channel = 0.5 * channel_width * dmath::sqrt(q) * scale;
            s.floor = floodplain_channels * s.channel;
            const double bed_height = s.bed_radius - planet.radius_m;
            s.detail = detail_at(bed_height);
            s.rise = 0.0;
            s.width = s.floor + s.channel;
            for (int round = 0; round < wall_rounds; ++round) {
                const double reach = (s.width / planet.radius_m) + cell_angle;
                s.rise = std::max(s.rise, beside.highest(c, reach, top) - bed_height);
                s.width = s.floor + std::max(2.0 * s.rise / steepest_wall, s.channel);
            }
        }
        course = smoothed(std::move(course));

        std::vector<model::SurfacePath::Vertex> valley_vertices;
        std::vector<model::SurfacePath::Vertex> channel_vertices;
        std::vector<model::SurfacePath::Vertex> bed_vertices;
        std::vector<model::ValleySection> sections;
        std::vector<model::ValleySection> channel_sections;
        valley_vertices.reserve(course.size());
        channel_vertices.reserve(course.size());
        bed_vertices.reserve(course.size());
        sections.reserve(course.size());
        channel_sections.reserve(course.size());
        double top_radius = 0.0;
        double channel_top = 0.0;
        double widest_channel = 0.0;
        for (const Station& s : course) {
            valley_vertices.push_back({.direction = s.direction, .width = s.width});
            bed_vertices.push_back({.direction = s.direction, .width = 2.0 * s.channel});
            sections.push_back({.bed_radius = s.bed_radius, .floor = s.floor, .rise = s.rise});
            // The channel's walls climb past whatever detail rises across the bed.
            const double rise = s.detail + s.channel;
            channel_vertices.push_back(
                {.direction = s.direction, .width = s.channel + (2.0 * rise / steepest_wall)});
            channel_sections.push_back(
                {.bed_radius = s.bed_radius, .floor = s.channel, .rise = rise});
            top_radius = std::max(top_radius, s.bed_radius + s.rise);
            channel_top = std::max(channel_top, s.bed_radius + rise);
            widest_channel = std::max(widest_channel, s.channel);
        }
        auto valley_course = model::SurfacePath::create(std::move(valley_vertices));
        auto channel_course = model::SurfacePath::create(std::move(channel_vertices));
        auto bed_course = model::SurfacePath::create(std::move(bed_vertices));
        if (!valley_course || !channel_course || !bed_course) {
            continue;
        }
        out.vertices += sections.size();
        out.valleys.push_back(model::Valley{
            .course = std::make_shared<const model::SurfacePath>(std::move(*valley_course)),
            .sections =
                std::make_shared<const std::vector<model::ValleySection>>(std::move(sections)),
            .reference_radius = planet.radius_m,
            .top_radius = top_radius + 1.0});
        out.channels.push_back(model::Valley{
            .course = std::make_shared<const model::SurfacePath>(std::move(*channel_course)),
            .sections = std::make_shared<const std::vector<model::ValleySection>>(
                std::move(channel_sections)),
            .reference_radius = planet.radius_m,
            .top_radius = channel_top + 1.0});
        const double wavelength = 8.0 * widest_channel;
        out.beds.push_back(model::SurfacePaint{
            .loop = nullptr,
            .course = std::make_shared<const model::SurfacePath>(std::move(*bed_course)),
            .material = planet.bed_material,
            .depth = planet.bed_depth_m,
            .reference_radius = planet.radius_m,
            .band = planet.band_m,
            .seed = dmath::hash(planet.seed, k),
            .wavelength = wavelength,
            .octaves = detail::octaves_to_leaf(wavelength, planet.leaf_size_m)});
    }
    return out;
}

} // namespace ws::world
