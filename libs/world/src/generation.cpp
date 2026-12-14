#include <ws/world/generation.hpp>

#include <ws/core/bytes.hpp>
#include <ws/core/log.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/spatial/units.hpp>
#include <ws/tectonics/simulation.hpp>
#include <ws/world/history.hpp>
#include <ws/world/relief.hpp>

#include <bit>
#include <chrono>
#include <cmath>
#include <format>

namespace ws::world {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("world.generation");
    return id;
}

constexpr std::string_view record_name = "world.generation";
constexpr std::uint8_t record_format = 2;

// Octaves from `wavelength` down to the leaf size, the finest detail the planet can hold.
// Halving exactly instead of taking a logarithm keeps the count identical on every machine.
int octaves_to_leaf(double wavelength, double leaf_size_m) {
    int octaves = 1;
    double finest = wavelength * 0.5;
    while (finest >= leaf_size_m && octaves < 32) {
        ++octaves;
        finest *= 0.5;
    }
    return octaves;
}

bool positive_finite(double v) {
    return std::isfinite(v) && v > 0.0;
}

} // namespace

std::string describe(const GenerationSettings& s) {
    const tectonics::Settings& t = s.tectonics;
    return std::format("radius {} m, relief {} m; tectonics on {} cells, {} plates, {} "
                       "continental, {} Myr at up to {} deg/Myr, rifts every {} Myr",
                       s.radius_m, s.relief_m, t.cells, t.plates, t.continental_fraction,
                       t.duration_myr, t.max_speed_deg_per_myr, t.rift_interval_myr);
}

Status validate(const GenerationSettings& settings) {
    if (!positive_finite(settings.radius_m) || !positive_finite(settings.relief_m) ||
        settings.relief_m >= settings.radius_m) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("generation needs a positive radius and a relief below it, "
                                      "not radius {} m and relief {} m",
                                      settings.radius_m, settings.relief_m));
    }
    return tectonics::validate(settings.tectonics);
}

Result<std::vector<model::Operation>>
planet_operations(std::uint64_t seed, const GenerationSettings& settings, double leaf_size_m) {
    if (auto valid = validate(settings); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    tectonics::Settings plates = settings.tectonics;
    plates.seed = dmath::derive(seed, "world.tectonics");
    auto simulation = tectonics::Simulation::create(plates);
    if (!simulation) {
        return std::unexpected{std::move(simulation.error())};
    }
    const auto started = std::chrono::steady_clock::now();
    simulation->run();
    log::info(channel(), "tectonics ran {} Myr on {} cells in {:.1f} s", simulation->time_myr(),
              simulation->grid().cell_count(),
              std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count());
    const Relief relief = tectonic_relief(*simulation, settings.radius_m, settings.relief_m);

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
                               .reference_radius = r};
    };
    std::vector<model::Operation> ops;
    ops.reserve(relief.uplifts.size() + 3);
    ops.emplace_back(
        model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = r + relief.base_height_m},
                       .combine = model::Combine::Add,
                       .material = bedrock});
    ops.insert(ops.end(), relief.uplifts.begin(), relief.uplifts.end());
    // Hills and fine detail the simulation is too coarse to show.
    ops.emplace_back(layer("world.detail.hills", 0.05 * r, 0.06 * settings.relief_m, 4));
    const double fine = 0.01 * r;
    ops.emplace_back(layer("world.detail.fine", fine, 0.02 * settings.relief_m,
                           octaves_to_leaf(fine, leaf_size_m)));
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
    if (!model || !radius || !relief || !cells || !plates || !fraction || !duration || !speed ||
        !rift) {
        return make_error(ErrorCode::Parse, "generation record is cut short");
    }
    if (*model != tectonics::model_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("the planet's tectonics ran under model {}; this build runs "
                                      "model {}",
                                      *model, tectonics::model_version));
    }
    if (!r.at_end()) {
        return make_error(ErrorCode::Corrupt, "generation record has trailing bytes");
    }
    GenerationSettings settings{.radius_m = std::bit_cast<double>(*radius),
                                .relief_m = std::bit_cast<double>(*relief),
                                .tectonics = {}};
    settings.tectonics.cells = *cells;
    settings.tectonics.plates = *plates;
    settings.tectonics.continental_fraction = std::bit_cast<double>(*fraction);
    settings.tectonics.duration_myr = std::bit_cast<double>(*duration);
    settings.tectonics.max_speed_deg_per_myr = std::bit_cast<double>(*speed);
    settings.tectonics.rift_interval_myr = std::bit_cast<double>(*rift);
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
    const double leaf = spatial::units_to_metres(frame.cell_edge(frame.leaf_depth()));
    auto planned = planet_operations(store.planet().seed, settings, leaf);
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

} // namespace ws::world
