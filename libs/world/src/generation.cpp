#include <ws/world/generation.hpp>

#include "octaves.hpp"

#include <ws/climate/climate.hpp>
#include <ws/core/bytes.hpp>
#include <ws/core/log.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/geodesic/grid.hpp>
#include <ws/hydrology/drainage.hpp>
#include <ws/model/evaluate.hpp>
#include <ws/model/ground.hpp>
#include <ws/spatial/units.hpp>
#include <ws/tectonics/simulation.hpp>
#include <ws/world/coats.hpp>
#include <ws/world/history.hpp>
#include <ws/world/relief.hpp>

#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <format>
#include <numbers>

namespace ws::world {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("world.generation");
    return id;
}

constexpr std::string_view record_name = "world.generation";
constexpr std::uint8_t record_format = 4;

bool positive_finite(double v) {
    return std::isfinite(v) && v > 0.0;
}

double seconds_since(std::chrono::steady_clock::time_point start) {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

// Sea level may lie this many reliefs from the radius.
constexpr double reach_reliefs = 2.0;
// Heights of the detail layers, in reliefs.
constexpr double hills_reliefs = 0.06;
constexpr double fine_reliefs = 0.02;
// Ridged crests and gullies on mountains, below what the simulation resolves: their height in
// reliefs and longest wavelength in the simulation's cells.
constexpr double mountain_reliefs = 0.12;
constexpr double mountain_wavelength_cells = 3.0;
// Crests wander by this fraction of their wavelength, over twice it, so they bend as they run.
constexpr double crest_warp = 0.35;
constexpr double crest_warp_wavelength = 2.0;
constexpr int crest_warp_octaves = 3;
// Gullies worn into every slope below what the simulation resolves: their depth in reliefs, the
// longest in the simulation's cells, and the slope on which they fully form.
constexpr double gully_reliefs = 0.06;
constexpr double gully_wavelength_cells = 2.0;
constexpr double gully_full_slope = 0.5;
// Gullies fade to the slope's mean level at the sea and to crests on peaks this many canonical
// kilometres above it.
constexpr double gully_peak_km = 4.0;
// How far relief outlines wander, and the longest wavelength they wander over, in the
// simulation's cells.
constexpr double warp_cells = 0.2;
constexpr double warp_wavelength_cells = 1.0;

// How much of the detail layers' height shows on ground this many canonical kilometres above
// the sea: plains and shelves stay smooth, mountains and the deep sea floor rough, and the coast
// keeps enough to fray without drowning lowland into lakes.
struct DetailStop {
    double km;
    double scale;
};
constexpr std::array detail_by_height{
    DetailStop{.km = -3.0, .scale = 0.6}, DetailStop{.km = -0.5, .scale = 0.1},
    DetailStop{.km = 0.0, .scale = 0.1},  DetailStop{.km = 0.5, .scale = 0.25},
    DetailStop{.km = 2.0, .scale = 0.7},  DetailStop{.km = 4.0, .scale = 1.0},
};
// Gullies deepen from nothing at the coast to their full depth as high above the sea as they are
// deep, so they seldom cut land below the sea; the shelf stays smooth, and the deep sea floor,
// where currents rather than rain wear it, wears less.
constexpr std::array gullies_by_height{
    DetailStop{.km = -1.5, .scale = 0.3},
    DetailStop{.km = -1.0, .scale = 0.0},
    DetailStop{.km = 0.0, .scale = 0.0},
    DetailStop{.km = 0.5, .scale = 1.0},
};
// Crests show only on high ground, growing sharper towards the peaks.
constexpr std::array mountains_by_height{
    DetailStop{.km = 0.5, .scale = 0.0},
    DetailStop{.km = 1.5, .scale = 0.5},
    DetailStop{.km = 3.0, .scale = 1.0},
};

std::vector<model::RampStop> ramp_of(const GenerationSettings& settings,
                                     std::span<const DetailStop> stops) {
    const double metres_per_km = settings.relief_m / canonical_peak_km;
    std::vector<model::RampStop> ramp;
    ramp.reserve(stops.size());
    for (const DetailStop& stop : stops) {
        ramp.push_back(
            {.height = settings.sea_level_m + (stop.km * metres_per_km), .scale = stop.scale});
    }
    return ramp;
}

// Every layer of detail added over the sculpted ground, as far as it can raise it.
std::vector<DetailLayer> detail_layers(const GenerationSettings& settings) {
    return {{.amplitude_m = hills_reliefs * settings.relief_m,
             .ramp = ramp_of(settings, detail_by_height)},
            {.amplitude_m = mountain_reliefs * settings.relief_m,
             .ramp = ramp_of(settings, mountains_by_height)},
            {.amplitude_m = fine_reliefs * settings.relief_m,
             .ramp = ramp_of(settings, detail_by_height)},
            {.amplitude_m = gully_reliefs * settings.relief_m,
             .ramp = ramp_of(settings, gullies_by_height)}};
}

// Coats reach past the ground by this many of the coarsest sample spacings, so the samples of
// every cell the surface crosses show them at every level of detail.
constexpr double coat_reach_spacings = 2.0;

// Heights in canonical km above the sea of the ground `ops` make above each cell's centre, read
// at the detail of the cells, within `ground_range` of the centre.
std::vector<double> ground_heights_km(std::span<const model::Operation> ops,
                                      const geodesic::Grid& grid,
                                      const GenerationSettings& settings,
                                      const model::Interval& ground_range) {
    const std::size_t n = grid.cell_count();
    std::vector<dmath::Vec3> directions(n);
    for (geodesic::CellId c = 0; c < n; ++c) {
        directions[c] = grid.centre(c);
    }
    const double cell_m =
        dmath::sqrt(4.0 * std::numbers::pi / static_cast<double>(n)) * settings.radius_m;
    const auto ground = model::ground_radii(ops, directions, ground_range, cell_m);
    const double to_canonical_km = canonical_peak_km / settings.relief_m;
    const double sea = settings.radius_m + settings.sea_level_m;
    std::vector<double> height_km(n);
    for (std::size_t c = 0; c < n; ++c) {
        double radius = ground_range.lo;
        if (const auto& found = ground[c]) {
            radius = *found;
        } else if (model::evaluate(ops, directions[c] * ground_range.hi, cell_m).distance <= 0.0) {
            // Solid to the top of the range: the ground is beyond it.
            radius = ground_range.hi;
        }
        height_km[c] = (radius - sea) * to_canonical_km;
    }
    return height_km;
}

// How far from the radius coats and beds act: the whole range the ground spans, and as far
// beyond as the coarsest samples need to show them.
double coat_band(const GenerationSettings& settings, const StoredDetail& detail,
                 const model::Interval& ground_range) {
    const double r = settings.radius_m;
    return std::max(r - ground_range.lo, ground_range.hi - r) +
           (coat_reach_spacings * detail.coarsest_spacing_m);
}

// The climate over a grid's cells, and the biome coats it lays.
struct ClimateRead {
    geodesic::Grid grid;
    std::vector<climate::Climate> climate;
    Coats coats;
};

// The climate read off the ground the operations make, found within `ground_range` of the
// centre, and its biomes coating the surface.
Result<ClimateRead> coat_by_biome(std::span<const model::Operation> ops, std::uint64_t seed,
                                  const GenerationSettings& settings, const StoredDetail& detail,
                                  const model::Interval& ground_range) {
    const auto started = std::chrono::steady_clock::now();
    auto grid = geodesic::Grid::create(geodesic::Grid::frequency_for_cells(settings.climate.cells));
    if (!grid) {
        return std::unexpected{std::move(grid.error())};
    }
    const std::size_t n = grid->cell_count();
    // The ground as the climate sees it: at the detail of its cells.
    const std::vector<double> height_km = ground_heights_km(ops, *grid, settings, ground_range);
    const double ground_s = seconds_since(started);
    const auto climate = climate::simulate(*grid, height_km, settings.climate);
    std::vector<climate::Classified> cells(n);
    std::array<std::size_t, climate::biome_count> share{};
    for (std::size_t c = 0; c < n; ++c) {
        cells[c] = climate::classify(climate[c], height_km[c]);
        ++share.at(static_cast<std::size_t>(cells[c].biome));
    }
    Coats coats = biome_coats(*grid, cells,
                              {.radius_m = settings.radius_m,
                               .band_m = coat_band(settings, detail, ground_range),
                               .depth_m = settings.soil_depth_m,
                               .leaf_size_m = detail.leaf_size_m,
                               .seed = seed});
    std::string shares;
    for (std::size_t b = 0; b < share.size(); ++b) {
        if (share.at(b) > 0) {
            shares +=
                std::format("{}{} {:.1f}%", shares.empty() ? "" : ", ",
                            climate::name(static_cast<climate::Biome>(b)),
                            100.0 * static_cast<double>(share.at(b)) / static_cast<double>(n));
        }
    }
    log::info(channel(),
              "climate on {} cells: ground read in {:.1f} s, {} biome regions coated with {} "
              "vertices in {:.1f} s ({} dropped); {}",
              n, ground_s, coats.regions, coats.vertices, seconds_since(started), coats.dropped,
              shares);
    return ClimateRead{.grid = std::move(*grid), .climate = climate, .coats = std::move(coats)};
}

// The valleys the rivers cut through the ground `cut_into` makes, before the finer detail is
// added, and the beds they run over, draining rain from the climate's cells over the ground
// `relief` makes.
Result<RiverValleys> carve_rivers(std::span<const model::Operation> relief,
                                  std::span<const model::Operation> cut_into, std::uint64_t seed,
                                  const GenerationSettings& settings, const StoredDetail& detail,
                                  const model::Interval& ground_range, const ClimateRead& read) {
    const auto started = std::chrono::steady_clock::now();
    auto grid = geodesic::Grid::create(geodesic::Grid::frequency_for_cells(settings.rivers.cells));
    if (!grid) {
        return std::unexpected{std::move(grid.error())};
    }
    const std::vector<double> height_km = ground_heights_km(relief, *grid, settings, ground_range);
    const double ground_s = seconds_since(started);
    std::vector<double> runoff(grid->cell_count());
    for (geodesic::CellId c = 0; c < grid->cell_count(); ++c) {
        const climate::Climate& here = read.climate[read.grid.nearest(grid->centre(c))];
        runoff[c] = hydrology::runoff_mm(here.precipitation_mm, here.mean_c);
    }
    RiverValleys valleys = river_valleys(
        {.grid = &*grid, .height_km = height_km, .runoff_mm = runoff, .cut_into = cut_into},
        settings.rivers,
        {.radius_m = settings.radius_m,
         .sea_level_m = settings.sea_level_m,
         .metres_per_km = settings.relief_m / canonical_peak_km,
         .detail = detail_layers(settings),
         .bed_material = riverbed,
         .lake_material = lakebed,
         .bed_depth_m = settings.soil_depth_m,
         .band_m = coat_band(settings, detail, ground_range),
         .leaf_size_m = detail.leaf_size_m,
         .seed = dmath::derive(seed, "world.rivers")});
    log::info(
        channel(),
        "rivers on {} cells: ground read in {:.1f} s, {} valleys of {} vertices, channels of {} "
        "vertices, {} oxbows of {} vertices in {:.1f} s",
        grid->cell_count(), ground_s, valleys.valleys.size(), valleys.vertices,
        valleys.channel_vertices, valleys.oxbows.size(), valleys.oxbow_vertices,
        seconds_since(started));
    return valleys;
}

} // namespace

std::string describe(const GenerationSettings& s) {
    const tectonics::Settings& t = s.tectonics;
    const climate::Settings& c = s.climate;
    return std::format("radius {} m, relief {} m, sea level {} m, soil {} m; tectonics on {} "
                       "cells, {} plates, {} continental, {} Myr at up to {} deg/Myr, rifts every "
                       "{} Myr; climate on {} cells, tilt {} deg, day {} h{}, {:+} C; rivers on {} "
                       "cells from {} m3/s",
                       s.radius_m, s.relief_m, s.sea_level_m, s.soil_depth_m, t.cells, t.plates,
                       t.continental_fraction, t.duration_myr, t.max_speed_deg_per_myr,
                       t.rift_interval_myr, c.cells, c.axial_tilt_deg, c.rotation_period_h,
                       c.retrograde ? " retrograde" : "", c.temperature_offset_c, s.rivers.cells,
                       s.rivers.min_discharge_m3s);
}

Status validate(const GenerationSettings& settings) {
    if (!positive_finite(settings.radius_m) || !positive_finite(settings.relief_m) ||
        settings.relief_m >= settings.radius_m) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("generation needs a positive radius and a relief below it, "
                                      "not radius {} m and relief {} m",
                                      settings.radius_m, settings.relief_m));
    }
    if (!std::isfinite(settings.sea_level_m) ||
        std::abs(settings.sea_level_m) >= reach_reliefs * settings.relief_m) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("the sea level must lie within twice the relief of the "
                                      "radius, not {} m",
                                      settings.sea_level_m));
    }
    if (!std::isfinite(settings.soil_depth_m) || settings.soil_depth_m < 0.0) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("the soil depth must be finite and not negative, not {} m",
                                      settings.soil_depth_m));
    }
    if (auto plates = tectonics::validate(settings.tectonics); !plates) {
        return plates;
    }
    if (auto rivers = validate(settings.rivers); !rivers) {
        return rivers;
    }
    return climate::validate(settings.climate);
}

Result<std::vector<model::Operation>> planet_operations(std::uint64_t seed,
                                                        const GenerationSettings& settings,
                                                        const StoredDetail& detail) {
    if (auto valid = validate(settings); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    if (!positive_finite(detail.leaf_size_m) ||
        !(detail.coarsest_spacing_m >= detail.leaf_size_m) ||
        !std::isfinite(detail.coarsest_spacing_m)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("a planet needs a leaf size and a coarsest spacing no finer, "
                                      "not {} m and {} m",
                                      detail.leaf_size_m, detail.coarsest_spacing_m));
    }
    const double leaf_size_m = detail.leaf_size_m;
    tectonics::Settings plates = settings.tectonics;
    plates.seed = dmath::derive(seed, "world.tectonics");
    auto simulation = tectonics::Simulation::create(plates);
    if (!simulation) {
        return std::unexpected{std::move(simulation.error())};
    }
    const auto started = std::chrono::steady_clock::now();
    simulation->run();
    log::info(channel(), "tectonics ran {} Myr on {} cells in {:.1f} s", simulation->time_myr(),
              simulation->grid().cell_count(), seconds_since(started));
    const Relief relief =
        tectonic_relief(*simulation, settings.radius_m, settings.relief_m, settings.sea_level_m);

    const double r = settings.radius_m;
    const auto layer = [&](std::string_view purpose, double wavelength, double amplitude,
                           int octaves) {
        return model::Displace{.seed = dmath::derive(seed, purpose),
                               .anchor = model::Anchor::Surface,
                               .pattern = model::Pattern::Rolling,
                               .amplitude = amplitude,
                               .wavelength = wavelength,
                               .octaves = octaves,
                               .gain = 0.5,
                               .reference_radius = r,
                               .ramp = ramp_of(settings, detail_by_height)};
    };
    // The outlines wander by a fraction of the simulation's cell, below what it can place, in
    // fractal detail down to the leaves: coasts and slopes take natural shapes at every scale.
    const model::Warp wander{
        .seed = dmath::derive(seed, "world.relief.warp"),
        .amplitude = warp_cells * relief.cell_m,
        .wavelength = warp_wavelength_cells * relief.cell_m,
        .octaves = detail::octaves_to_leaf(warp_wavelength_cells * relief.cell_m, leaf_size_m)};
    std::vector<model::Operation> ops;
    ops.reserve(relief.uplifts.size() + 3);
    ops.emplace_back(
        model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = r + relief.base_height_m},
                       .combine = model::Combine::Add,
                       .material = bedrock});
    for (model::Uplift u : relief.uplifts) {
        u.warp = wander;
        ops.emplace_back(std::move(u));
    }
    // Hills, mountain crests and fine detail the simulation is too coarse to show.
    std::vector<model::Operation> details;
    details.emplace_back(
        layer("world.detail.hills", 0.05 * r, hills_reliefs * settings.relief_m, 4));
    const double crests = mountain_wavelength_cells * relief.cell_m;
    model::Displace mountains =
        layer("world.detail.mountains", crests, mountain_reliefs * settings.relief_m,
              detail::octaves_to_leaf(crests, leaf_size_m));
    mountains.pattern = model::Pattern::Ridged;
    mountains.ramp = ramp_of(settings, mountains_by_height);
    mountains.warp = {.seed = dmath::derive(seed, "world.detail.mountains.warp"),
                      .amplitude = crest_warp * crests,
                      .wavelength = crest_warp_wavelength * crests,
                      .octaves = crest_warp_octaves};
    details.emplace_back(std::move(mountains));
    const double fine = 0.01 * r;
    details.emplace_back(layer("world.detail.fine", fine, fine_reliefs * settings.relief_m,
                               detail::octaves_to_leaf(fine, leaf_size_m)));
    const double gully_wavelength = gully_wavelength_cells * relief.cell_m;
    const model::Erode gullies{.seed = dmath::derive(seed, "world.detail.gullies"),
                               .amplitude = gully_reliefs * settings.relief_m,
                               .wavelength = gully_wavelength,
                               .octaves = detail::octaves_to_leaf(gully_wavelength, leaf_size_m),
                               .gain = 0.5,
                               .full_slope = gully_full_slope,
                               .foot_height = settings.sea_level_m,
                               .peak_height =
                                   settings.sea_level_m +
                                   (gully_peak_km * settings.relief_m / canonical_peak_km),
                               .reference_radius = r,
                               .ramp = ramp_of(settings, gullies_by_height)};
    const double layers =
        (hills_reliefs + mountain_reliefs + fine_reliefs + gully_reliefs) * settings.relief_m;
    const model::Interval ground_range{.lo = r + relief.lowest_m - layers,
                                       .hi = r + relief.highest_m + layers};
    const std::size_t sculpted = ops.size();
    ops.insert(ops.end(), details.begin(), details.end());
    auto read = coat_by_biome(ops, seed, settings, detail, ground_range);
    if (!read) {
        return std::unexpected{std::move(read.error())};
    }
    // Rivers drain the sculpted relief and the hills on it, gathering in the hollows between
    // them rather than running straight down even slopes. Their valleys shape the relief before
    // detail roughens it, and their channels keep their beds smooth through that detail.
    ops.resize(sculpted + 1);
    auto rivers = carve_rivers(ops, std::span(ops).first(sculpted), seed, settings, detail,
                               ground_range, *read);
    ops.resize(sculpted);
    if (!rivers) {
        return std::unexpected{std::move(rivers.error())};
    }
    ops.insert(ops.end(), rivers->valleys.begin(), rivers->valleys.end());
    ops.insert(ops.end(), details.begin(), details.end());
    // Gullies run down the slopes the valleys and detail leave, into the valleys.
    ops.emplace_back(gullies);
    ops.insert(ops.end(), rivers->channels.begin(), rivers->channels.end());
    ops.insert(ops.end(), rivers->oxbows.begin(), rivers->oxbows.end());
    ops.insert(ops.end(), read->coats.paints.begin(), read->coats.paints.end());
    ops.insert(ops.end(), rivers->beds.begin(), rivers->beds.end());
    ops.insert(ops.end(), rivers->lakebeds.begin(), rivers->lakebeds.end());
    return ops;
}

std::vector<std::byte> encode_generation(const GenerationSettings& settings) {
    const tectonics::Settings& t = settings.tectonics;
    ByteWriter w;
    w.write(record_format);
    w.write(generator_version);
    w.write(tectonics::model_version);
    w.write(std::bit_cast<std::uint64_t>(settings.radius_m));
    w.write(std::bit_cast<std::uint64_t>(settings.relief_m));
    w.write(t.cells);
    w.write(static_cast<std::int32_t>(t.plates));
    for (const double v :
         {t.continental_fraction, t.duration_myr, t.max_speed_deg_per_myr, t.rift_interval_myr}) {
        w.write(std::bit_cast<std::uint64_t>(v));
    }
    const climate::Settings& c = settings.climate;
    w.write(climate::model_version);
    w.write(std::bit_cast<std::uint64_t>(settings.sea_level_m));
    w.write(std::bit_cast<std::uint64_t>(settings.soil_depth_m));
    w.write(c.cells);
    w.write(static_cast<std::uint8_t>(c.retrograde ? 1 : 0));
    for (const double v : {c.axial_tilt_deg, c.rotation_period_h, c.temperature_offset_c}) {
        w.write(std::bit_cast<std::uint64_t>(v));
    }
    w.write(settings.rivers.cells);
    w.write(std::bit_cast<std::uint64_t>(settings.rivers.min_discharge_m3s));
    return std::move(w).take();
}

Result<GenerationSettings> decode_generation(std::span<const std::byte> data) {
    ByteReader r{data};
    const auto format = r.read<std::uint8_t>();
    const auto version = r.read<std::uint32_t>();
    if (!format || !version) {
        return make_error(ErrorCode::Parse, "generation record is cut short");
    }
    if (*format != record_format || *version != generator_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("the planet was generated by generator {} (record format "
                                      "{}); this build generates with generator {}",
                                      *version, *format, generator_version));
    }
    const auto model = r.read<std::uint32_t>();
    const auto radius = r.read<std::uint64_t>();
    const auto relief = r.read<std::uint64_t>();
    const auto cells = r.read<std::uint64_t>();
    const auto plates = r.read<std::int32_t>();
    const auto fraction = r.read<std::uint64_t>();
    const auto duration = r.read<std::uint64_t>();
    const auto speed = r.read<std::uint64_t>();
    const auto rift = r.read<std::uint64_t>();
    const auto climate_model = r.read<std::uint32_t>();
    const auto sea = r.read<std::uint64_t>();
    const auto soil = r.read<std::uint64_t>();
    const auto climate_cells = r.read<std::uint64_t>();
    const auto retrograde = r.read<std::uint8_t>();
    const auto tilt = r.read<std::uint64_t>();
    const auto period = r.read<std::uint64_t>();
    const auto offset = r.read<std::uint64_t>();
    const auto river_cells = r.read<std::uint64_t>();
    const auto river_discharge = r.read<std::uint64_t>();
    if (!model || !radius || !relief || !cells || !plates || !fraction || !duration || !speed ||
        !rift || !climate_model || !sea || !soil || !climate_cells || !retrograde || !tilt ||
        !period || !offset || !river_cells || !river_discharge) {
        return make_error(ErrorCode::Parse, "generation record is cut short");
    }
    if (*model != tectonics::model_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("the planet's tectonics ran under model {}; this build runs "
                                      "model {}",
                                      *model, tectonics::model_version));
    }
    if (*climate_model != climate::model_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("the planet's climate was worked out under model {}; this "
                                      "build works under model {}",
                                      *climate_model, climate::model_version));
    }
    if (*retrograde > 1) {
        return make_error(ErrorCode::Corrupt, "generation record holds an impossible flag");
    }
    if (!r.at_end()) {
        return make_error(ErrorCode::Corrupt, "generation record has trailing bytes");
    }
    GenerationSettings settings;
    settings.radius_m = std::bit_cast<double>(*radius);
    settings.relief_m = std::bit_cast<double>(*relief);
    settings.tectonics.cells = *cells;
    settings.tectonics.plates = *plates;
    settings.tectonics.continental_fraction = std::bit_cast<double>(*fraction);
    settings.tectonics.duration_myr = std::bit_cast<double>(*duration);
    settings.tectonics.max_speed_deg_per_myr = std::bit_cast<double>(*speed);
    settings.tectonics.rift_interval_myr = std::bit_cast<double>(*rift);
    settings.sea_level_m = std::bit_cast<double>(*sea);
    settings.soil_depth_m = std::bit_cast<double>(*soil);
    settings.climate.cells = *climate_cells;
    settings.climate.retrograde = *retrograde == 1;
    settings.climate.axial_tilt_deg = std::bit_cast<double>(*tilt);
    settings.climate.rotation_period_h = std::bit_cast<double>(*period);
    settings.climate.temperature_offset_c = std::bit_cast<double>(*offset);
    settings.rivers.cells = *river_cells;
    settings.rivers.min_discharge_m3s = std::bit_cast<double>(*river_discharge);
    if (!validate(settings)) {
        return make_error(ErrorCode::Corrupt, "generation record holds impossible settings");
    }
    return settings;
}

Result<Generated> generate(terrain_store::TerrainStore& store, const GenerationSettings& settings) {
    if (auto valid = validate(settings); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    auto existing = store.get_planet_data(record_name);
    if (!existing) {
        return std::unexpected{std::move(existing.error())};
    }
    if (existing->has_value()) {
        auto recorded = decode_generation(**existing);
        if (!recorded) {
            return std::unexpected{std::move(recorded.error())};
        }
        if (*recorded != settings) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("the planet was generated from other settings: {}",
                                          describe(*recorded)));
        }
        return Generated{.created = false, .operations = 0};
    }
    auto latest = store.latest_edit_sequence();
    if (!latest) {
        return std::unexpected{std::move(latest.error())};
    }
    if (*latest != 0) {
        return make_error(
            ErrorCode::Corrupt,
            std::format("the history holds {} edits but no generation record", *latest));
    }

    const spatial::OctreeFrame& frame = store.planet().frame;
    const StoredDetail detail{
        .leaf_size_m = spatial::units_to_metres(frame.cell_edge(frame.leaf_depth())),
        .coarsest_spacing_m = spatial::units_to_metres(store.layout().sample_spacing(0))};
    auto planned = planet_operations(store.planet().seed, settings, detail);
    if (!planned) {
        return std::unexpected{std::move(planned.error())};
    }
    const std::vector<model::Operation>& ops = *planned;
    terrain_store::Batch batch;
    batch.edits.reserve(ops.size());
    for (const model::Operation& op : ops) {
        auto edit = edit_for(frame, op, generation_author);
        if (!edit) {
            return std::unexpected{std::move(edit.error())};
        }
        batch.edits.push_back(std::move(*edit));
    }
    batch.data.push_back({.name = std::string{record_name}, .data = encode_generation(settings)});
    if (auto committed = store.commit(batch); !committed) {
        return std::unexpected{std::move(committed.error())};
    }
    log::info(channel(), "generated a planet of radius {} m and relief {} m: {} operations",
              settings.radius_m, settings.relief_m, ops.size());
    return Generated{.created = true, .operations = ops.size()};
}

Result<std::vector<std::byte>> generation_record(terrain_store::TerrainStore& store) {
    auto existing = store.get_planet_data(record_name);
    if (!existing) {
        return std::unexpected{std::move(existing.error())};
    }
    if (!existing->has_value()) {
        return make_error(ErrorCode::NotFound, "the planet was never generated");
    }
    return std::move(**existing);
}

Result<std::uint64_t> generated_through(terrain_store::TerrainStore& store) {
    if (auto record = generation_record(store); !record) {
        return std::unexpected{std::move(record.error())};
    }
    auto latest = store.latest_edit_sequence();
    if (!latest) {
        return std::unexpected{std::move(latest.error())};
    }
    // Generated edits run from the first unbroken, so the last is found by halving.
    std::uint64_t low = 0;
    std::uint64_t high = *latest;
    while (low < high) {
        const std::uint64_t middle = low + ((high - low + 1) / 2);
        auto edit = store.get_edit(middle);
        if (!edit) {
            return std::unexpected{std::move(edit.error())};
        }
        if (edit->has_value() && (*edit)->author == generation_author) {
            low = middle;
        } else {
            high = middle - 1;
        }
    }
    return low;
}

} // namespace ws::world
