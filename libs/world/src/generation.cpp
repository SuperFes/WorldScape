#include <ws/world/generation.hpp>

#include <ws/core/bytes.hpp>
#include <ws/core/log.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/spatial/units.hpp>
#include <ws/world/history.hpp>

#include <bit>
#include <cmath>
#include <format>

namespace ws::world {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("world.generation");
    return id;
}

constexpr std::string_view record_name = "world.generation";
constexpr std::uint8_t record_format = 1;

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

Status validate(const GenerationSettings& settings) {
    if (!positive_finite(settings.radius_m) || !positive_finite(settings.relief_m) ||
        settings.relief_m >= settings.radius_m) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("generation needs a positive radius and a relief below it, "
                                      "not radius {} m and relief {} m",
                                      settings.radius_m, settings.relief_m));
    }
    return {};
}

std::vector<model::Operation> base_planet(std::uint64_t seed, const GenerationSettings& settings,
                                          double leaf_size_m) {
    const double r = settings.radius_m;
    const double relief = settings.relief_m;
    const auto layer = [&](std::string_view purpose, model::Pattern pattern, double wavelength,
                           double amplitude, int octaves) {
        return model::Displace{.seed = dmath::derive(seed, purpose),
                               .anchor = model::Anchor::Surface,
                               .pattern = pattern,
                               .amplitude = amplitude,
                               .wavelength = wavelength,
                               .octaves = octaves,
                               .gain = 0.5,
                               .reference_radius = r};
    };
    const double detail_wavelength = 0.01 * r;
    return {
        model::ShapeOp{.shape = model::Sphere{.centre = {}, .radius = r},
                       .combine = model::Combine::Add,
                       .material = bedrock},
        layer("world.base.continents", model::Pattern::Rolling, 0.6 * r, relief, 4),
        layer("world.base.ranges", model::Pattern::Ridged, 0.2 * r, 0.5 * relief, 4),
        layer("world.base.detail", model::Pattern::Rolling, detail_wavelength, 0.04 * relief,
              octaves_to_leaf(detail_wavelength, leaf_size_m)),
    };
}

std::vector<std::byte> encode_generation(const GenerationSettings& settings) {
    ByteWriter w;
    w.write(record_format);
    w.write(generator_version);
    w.write(std::bit_cast<std::uint64_t>(settings.radius_m));
    w.write(std::bit_cast<std::uint64_t>(settings.relief_m));
    return std::move(w).take();
}

Result<GenerationSettings> decode_generation(std::span<const std::byte> data) {
    ByteReader r{data};
    const auto format = r.read<std::uint8_t>();
    const auto version = r.read<std::uint32_t>();
    const auto radius = r.read<std::uint64_t>();
    const auto relief = r.read<std::uint64_t>();
    if (!format || !version || !radius || !relief) {
        return make_error(ErrorCode::Parse, "generation record is cut short");
    }
    if (*format != record_format || *version != generator_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("generation record format {} from generator {}; this build "
                                      "reads format {} from generator {}",
                                      *format, *version, record_format, generator_version));
    }
    if (!r.at_end()) {
        return make_error(ErrorCode::Corrupt, "generation record has trailing bytes");
    }
    const GenerationSettings settings{.radius_m = std::bit_cast<double>(*radius),
                                      .relief_m = std::bit_cast<double>(*relief)};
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
            return make_error(
                ErrorCode::InvalidArgument,
                std::format("the planet was generated with radius {} m and relief {} m, not "
                            "radius {} m and relief {} m",
                            recorded->radius_m, recorded->relief_m, settings.radius_m,
                            settings.relief_m));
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
    const std::vector<model::Operation> ops = base_planet(store.planet().seed, settings, leaf);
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
