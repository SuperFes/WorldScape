#include <ws/model/chunk.hpp>

#include <ws/model/evaluate.hpp>
#include <ws/spatial/units.hpp>

#include <cmath>
#include <format>
#include <optional>
#include <utility>

namespace ws::model {

namespace {

// Distances this many sample spacings from the surface or farther are stored saturated.
constexpr double saturation_spacings =
    static_cast<double>(terrain::distance_max) / terrain::distance_steps_per_spacing;

double box_gap(const Box& a, const Box& b) noexcept {
    const auto axis = [](double lo0, double hi0, double lo1, double hi1) {
        return std::fmax(std::fmax(lo1 - hi0, lo0 - hi1), 0.0);
    };
    const double x = axis(a.min.x, a.max.x, b.min.x, b.max.x);
    const double y = axis(a.min.y, a.max.y, b.min.y, b.max.y);
    const double z = axis(a.min.z, a.max.z, b.min.z, b.max.z);
    return std::sqrt((x * x) + (y * y) + (z * z));
}

Result<Vec3> model_position(const terrain::ChunkLayout& layout, spatial::WorldPos p) {
    const auto metres = spatial::relative_metres(p, layout.frame().centre());
    if (!metres) {
        return make_error(ErrorCode::OutOfRange, "sample position is out of range of the planet");
    }
    return *metres;
}

} // namespace

Result<ChunkFrame> chunk_frame(const terrain::ChunkLayout& layout, spatial::CellKey key) {
    if (!layout.is_chunk(key)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("{} is deeper than the finest chunk depth {}",
                                      key.to_string(), layout.finest_depth()));
    }
    constexpr unsigned last = terrain::chunk_edge - 1;
    auto first = model_position(layout, layout.sample_position(key, 0, 0, 0));
    auto final = model_position(layout, layout.sample_position(key, last, last, last));
    if (!first || !final) {
        return std::unexpected{first ? final.error() : first.error()};
    }
    return ChunkFrame{
        .samples = Box{.min = *first, .max = *final},
        .spacing = spatial::units_to_metres(layout.sample_spacing(key.depth())),
    };
}

double lookaround_reach(double lookaround) {
    // Fields made by raising heights change faster than a true distance on steep ground, by the
    // square root of one plus the slope squared: 4 holds slopes under 3.8, about 75 degrees.
    constexpr double steepest_field = 4.0;
    return (1.0 + steepest_field) * lookaround;
}

std::vector<bool> relevant_mask(std::span<const Operation> ops, const ChunkFrame& frame) {
    std::vector<bool> keep(ops.size(), false);
    const std::vector<double> reads = lookarounds(ops, frame.spacing);
    double later_reach = 0.0;
    double later_lookaround = 0.0;
    const double saturation = saturation_spacings * frame.spacing;
    // Only operations that are kept can move what this chunk sees: one acting farther away changes
    // values there only where they stay beyond its distance, which already saturates. Operations
    // reading the field around a point see that much farther out.
    for (std::size_t i = ops.size(); i-- > 0;) {
        const Operation& op = ops[i];
        keep[i] =
            box_gap(influence(op), frame.samples) < saturation + later_reach + later_lookaround;
        if (keep[i]) {
            later_reach += reach_within(op, frame.samples);
            later_lookaround += lookaround_reach(reads[i]);
        }
    }
    return keep;
}

std::vector<Operation> relevant_operations(std::span<const Operation> ops,
                                           const ChunkFrame& frame) {
    const std::vector<bool> keep = relevant_mask(ops, frame);
    std::vector<Operation> kept;
    for (std::size_t i = 0; i < ops.size(); ++i) {
        if (keep[i]) {
            kept.push_back(ops[i]);
        }
    }
    return kept;
}

namespace {

// Samples are evaluated in blocks of this many along each axis, each split into finer blocks.
constexpr unsigned block_edge = 8;
constexpr unsigned fine_block_edge = 4;
static_assert(terrain::chunk_edge % block_edge == 0 && block_edge % fine_block_edge == 0);

// Calls visit(x, y, z) at the first corner of each block, `step` along each axis, of a cube.
template <typename Visit>
void for_each_block(unsigned cube, unsigned step, const Visit& visit) {
    for (unsigned z = 0; z < cube; z += step) {
        for (unsigned y = 0; y < cube; y += step) {
            for (unsigned x = 0; x < cube; x += step) {
                visit(x, y, z);
            }
        }
    }
}

terrain::Sample quantize(const FieldSample& f, double spacing) {
    const terrain::Distance d = terrain::quantize_distance(f.distance / spacing);
    return {.distance = d, .material = d <= 0 ? f.material : terrain::material_none};
}

// The one sample every point of a bounded region quantizes to, if there is one: open space or
// solid ground of one material farther from the surface than stored distances reach.
std::optional<terrain::Sample> uniform_sample(const FieldBound& range, double spacing) {
    if (terrain::quantize_distance(range.distance.lo / spacing) == terrain::distance_max) {
        return terrain::open_space;
    }
    if (terrain::quantize_distance(range.distance.hi / spacing) == terrain::distance_min &&
        range.material && *range.material != terrain::material_none) {
        return terrain::Sample{.distance = terrain::distance_min, .material = *range.material};
    }
    return std::nullopt;
}

} // namespace

Result<terrain::ChunkSamples> sample_chunk(const terrain::ChunkLayout& layout, spatial::CellKey key,
                                           std::span<const Operation> ops) {
    auto frame = chunk_frame(layout, key);
    if (!frame) {
        return std::unexpected{std::move(frame.error())};
    }
    const std::vector<Operation> active = relevant_operations(ops, *frame);
    const double spacing = frame->spacing;

    const Evaluator field(active, frame->samples, spacing);
    if (const auto uniform = uniform_sample(field.bound(), spacing)) {
        return terrain::ChunkSamples::filled(*uniform);
    }

    // Blocks, then smaller blocks within them, narrow what each operation needs further; those
    // wholly in open space or solid ground need no evaluating.
    const Vec3 origin = frame->samples.min;
    const auto at = [&](unsigned x, unsigned y, unsigned z) {
        return origin + (Vec3{.x = static_cast<double>(x),
                              .y = static_cast<double>(y),
                              .z = static_cast<double>(z)} *
                         spacing);
    };
    std::vector<terrain::Sample> samples(terrain::chunk_volume);
    const auto fill = [&](const Evaluator& parent, unsigned x0, unsigned y0, unsigned z0,
                          unsigned edge) {
        Evaluator local = parent.within(
            Box{.min = at(x0, y0, z0), .max = at(x0 + edge - 1, y0 + edge - 1, z0 + edge - 1)});
        const auto uniform = uniform_sample(local.bound(), spacing);
        if (uniform || edge == fine_block_edge) {
            for (unsigned z = z0; z < z0 + edge; ++z) {
                for (unsigned y = y0; y < y0 + edge; ++y) {
                    for (unsigned x = x0; x < x0 + edge; ++x) {
                        samples[terrain::ChunkSamples::index(x, y, z)] =
                            uniform ? *uniform : quantize(local(at(x, y, z)), spacing);
                    }
                }
            }
            return std::optional<Evaluator>{};
        }
        return std::optional{std::move(local)};
    };
    for_each_block(terrain::chunk_edge, block_edge, [&](unsigned bx, unsigned by, unsigned bz) {
        const auto open = fill(field, bx, by, bz, block_edge);
        if (open) {
            for_each_block(block_edge, fine_block_edge, [&](unsigned x, unsigned y, unsigned z) {
                (void)fill(*open, bx + x, by + y, bz + z, fine_block_edge);
            });
        }
    });
    terrain::ChunkSamples result = terrain::ChunkSamples::from_dense(std::move(samples));
    result.compact();
    return result;
}

} // namespace ws::model
