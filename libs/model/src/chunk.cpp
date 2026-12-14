#include <ws/model/chunk.hpp>

#include "overloaded.hpp"

#include <ws/model/evaluate.hpp>
#include <ws/spatial/units.hpp>

#include <cmath>
#include <format>

namespace ws::model {

using detail::Overloaded;

namespace {

// Distances this many sample spacings from the surface or farther are stored saturated.
constexpr double saturation_spacings =
    static_cast<double>(terrain::distance_max) / terrain::distance_steps_per_spacing;

// How far the operation can move a distance anywhere.
double reach(const Operation& op) {
    return std::visit(Overloaded{
                          [](const ShapeOp& o) { return 1.25 * o.blend; },
                          [](const Displace& o) { return o.amplitude; },
                          [](const Paint&) { return 0.0; },
                      },
                      op);
}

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

std::vector<Operation> relevant_operations(std::span<const Operation> ops,
                                           const ChunkFrame& frame) {
    std::vector<bool> keep(ops.size(), false);
    double later_reach = 0.0;
    const double saturation = saturation_spacings * frame.spacing;
    // Only operations that are kept can move what this chunk sees: one acting farther away changes
    // values there only where they stay beyond its distance, which already saturates.
    for (std::size_t i = ops.size(); i-- > 0;) {
        const Operation& op = ops[i];
        keep[i] = box_gap(influence(op), frame.samples) < saturation + later_reach;
        if (keep[i]) {
            later_reach += reach(op);
        }
    }
    std::vector<Operation> kept;
    for (std::size_t i = 0; i < ops.size(); ++i) {
        if (keep[i]) {
            kept.push_back(ops[i]);
        }
    }
    return kept;
}

Result<terrain::ChunkSamples> sample_chunk(const terrain::ChunkLayout& layout, spatial::CellKey key,
                                           std::span<const Operation> ops) {
    auto frame = chunk_frame(layout, key);
    if (!frame) {
        return std::unexpected{std::move(frame.error())};
    }
    const std::vector<Operation> active = relevant_operations(ops, *frame);
    const double spacing = frame->spacing;

    const FieldBound range = bound(active, frame->samples);
    if (terrain::quantize_distance(range.distance.lo / spacing) == terrain::distance_max) {
        return terrain::ChunkSamples::filled(terrain::open_space);
    }
    if (terrain::quantize_distance(range.distance.hi / spacing) == terrain::distance_min &&
        range.material && *range.material != terrain::material_none) {
        return terrain::ChunkSamples::filled(
            terrain::Sample{.distance = terrain::distance_min, .material = *range.material});
    }

    const Vec3 origin = frame->samples.min;
    std::vector<terrain::Sample> samples(terrain::chunk_volume);
    for (unsigned z = 0; z < terrain::chunk_edge; ++z) {
        for (unsigned y = 0; y < terrain::chunk_edge; ++y) {
            for (unsigned x = 0; x < terrain::chunk_edge; ++x) {
                const Vec3 p = origin + (Vec3{.x = static_cast<double>(x),
                                              .y = static_cast<double>(y),
                                              .z = static_cast<double>(z)} *
                                         spacing);
                const FieldSample f = evaluate(active, p, spacing);
                const terrain::Distance d = terrain::quantize_distance(f.distance / spacing);
                samples[terrain::ChunkSamples::index(x, y, z)] = terrain::Sample{
                    .distance = d, .material = d <= 0 ? f.material : terrain::material_none};
            }
        }
    }
    terrain::ChunkSamples result = terrain::ChunkSamples::from_dense(std::move(samples));
    result.compact();
    return result;
}

} // namespace ws::model
