#include <ws/world/map.hpp>

#include <ws/core/log.hpp>
#include <ws/core/parallel.hpp>
#include <ws/dmath/math.hpp>
#include <ws/dmath/vec3.hpp>
#include <ws/spatial/units.hpp>
#include <ws/terrain/chunk.hpp>
#include <ws/world/chunk_source.hpp>
#include <ws/world/materials.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <format>
#include <limits>
#include <memory>
#include <numbers>
#include <vector>

namespace ws::world {

namespace {

log::ChannelId channel() {
    static const log::ChannelId id = log::channel("world.map");
    return id;
}

using Vec3 = dmath::Vec3;

// Chunks kept in memory while tracing: more than the rows being traced at once reach.
constexpr std::size_t chunks_kept = 2048;
// Bands of rows each tracing thread takes in turn: enough to even out uneven bands.
constexpr std::size_t bands_per_thread = 4;

// The planet's distance field as stored at one chunk depth: the samples of every chunk at that
// depth form one lattice, interpolated across chunk boundaries.
class StoredField {
public:
    StoredField(const terrain::ChunkLayout& layout, ChunkSource& source, std::uint8_t depth)
        : source_(source), depth_(depth),
          spacing_m_(spatial::units_to_metres(layout.sample_spacing(depth))),
          nodes_((std::uint64_t{1} << depth) * terrain::chunk_edge) {
        const auto& frame = layout.frame();
        const auto min = spatial::relative_metres(frame.root_box().min, frame.centre());
        WS_ASSERT(min.has_value(), "the root box is representable");
        origin_ = *min;
    }

    [[nodiscard]] double spacing_m() const noexcept { return spacing_m_; }

    // Material of the solid corner nearest the surface among the lattice cell holding p; none
    // when no corner is solid or p lies outside the octree.
    Result<terrain::MaterialId> material(const Vec3& p) {
        std::array<std::uint64_t, 3> base{};
        const auto last = static_cast<double>(nodes_ - 1);
        const std::array<double, 3> u{(p.x - origin_.x) / spacing_m_,
                                      (p.y - origin_.y) / spacing_m_,
                                      (p.z - origin_.z) / spacing_m_};
        for (std::size_t a = 0; a < 3; ++a) {
            if (!std::isfinite(u.at(a)) || u.at(a) < 0.0 || u.at(a) > last) {
                return terrain::material_none;
            }
            base.at(a) = static_cast<std::uint64_t>(std::min(std::floor(u.at(a)), last - 1.0));
        }
        terrain::Sample best{.distance = terrain::distance_min, .material = terrain::material_none};
        for (unsigned corner = 0; corner < 8; ++corner) {
            auto s = node({base[0] + (corner & 1U), base[1] + ((corner >> 1U) & 1U),
                           base[2] + ((corner >> 2U) & 1U)});
            if (!s) {
                return std::unexpected{std::move(s.error())};
            }
            if (s->distance <= 0 && s->distance >= best.distance) {
                best = *s;
            }
        }
        return best.material;
    }

    // Signed distance in metres; outside the octree counts as far from anything.
    Result<double> distance(const Vec3& p) {
        const std::array<double, 3> u{(p.x - origin_.x) / spacing_m_,
                                      (p.y - origin_.y) / spacing_m_,
                                      (p.z - origin_.z) / spacing_m_};
        std::array<std::uint64_t, 3> base{};
        std::array<double, 3> t{};
        const auto last = static_cast<double>(nodes_ - 1);
        for (std::size_t a = 0; a < 3; ++a) {
            if (!std::isfinite(u.at(a)) || u.at(a) < 0.0 || u.at(a) > last) {
                return far();
            }
            const double f = std::min(std::floor(u.at(a)), last - 1.0);
            base.at(a) = static_cast<std::uint64_t>(f);
            t.at(a) = u.at(a) - f;
        }
        double sum = 0.0;
        for (unsigned corner = 0; corner < 8; ++corner) {
            const std::array<std::uint64_t, 3> n{base[0] + (corner & 1U),
                                                 base[1] + ((corner >> 1U) & 1U),
                                                 base[2] + ((corner >> 2U) & 1U)};
            auto value = node(n);
            if (!value) {
                return std::unexpected{std::move(value.error())};
            }
            double w = 1.0;
            for (std::size_t a = 0; a < 3; ++a) {
                const bool high = n.at(a) != base.at(a);
                w *= high ? t.at(a) : 1.0 - t.at(a);
            }
            sum += w * terrain::distance_spacings(value->distance) * spacing_m_;
        }
        return sum;
    }

private:
    [[nodiscard]] double far() const noexcept {
        return terrain::distance_spacings(terrain::distance_max) * spacing_m_;
    }

    Result<terrain::Sample> node(const std::array<std::uint64_t, 3>& n) {
        const auto key = spatial::CellKey::from_coord({.depth = depth_,
                                                       .x = n[0] >> terrain::chunk_log2,
                                                       .y = n[1] >> terrain::chunk_log2,
                                                       .z = n[2] >> terrain::chunk_log2});
        WS_ASSERT(key.has_value(), "lattice nodes lie inside the octree");
        // Neighbouring lookups nearly always land in the chunk used last.
        if (!last_ || last_->key != *key) {
            auto chunk = source_.get(*key);
            if (!chunk) {
                return std::unexpected{std::move(chunk.error())};
            }
            last_ = std::move(*chunk);
        }
        return sample(*last_, n);
    }

    [[nodiscard]] static terrain::Sample sample(const terrain::Chunk& chunk,
                                                const std::array<std::uint64_t, 3>& n) {
        constexpr std::uint64_t mask = terrain::chunk_edge - 1;
        return chunk.samples.at(static_cast<unsigned>(n[0] & mask),
                                static_cast<unsigned>(n[1] & mask),
                                static_cast<unsigned>(n[2] & mask));
    }

    ChunkSource& source_;
    std::uint8_t depth_;
    double spacing_m_;
    std::uint64_t nodes_;
    Vec3 origin_;
    std::shared_ptr<const terrain::Chunk> last_;
};

struct Column {
    double height = 0.0;
    enum class Kind : std::uint8_t { Ground, Open, Buried } kind = Kind::Ground;
    terrain::MaterialId material = terrain::material_none;
};

// The ground's material: that of the solid sample nearest the surface around where the column
// meets it.
Result<terrain::MaterialId> ground_material(StoredField& field, const Vec3& dir, double r) {
    for (int k = 0; k < 3; ++k) {
        auto m = field.material(dir * (r - ((0.25 + k) * field.spacing_m())));
        if (!m) {
            return std::unexpected{std::move(m.error())};
        }
        if (*m != terrain::material_none) {
            return *m;
        }
    }
    return terrain::material_none;
}

// Walks down from the top of the octree, stepping by half the stored distance (displaced ground
// can be steeper than a true distance field allows) and never less than half a sample, then
// narrows the crossing by bisection.
Result<Column> trace(StoredField& field, const Vec3& dir, double top, double radius) {
    const double min_step = 0.5 * field.spacing_m();
    double r = top;
    auto d = field.distance(dir * r);
    if (!d) {
        return std::unexpected{std::move(d.error())};
    }
    if (*d <= 0.0) {
        return Column{.height = top - radius, .kind = Column::Kind::Buried};
    }
    double above = r;
    while (*d > 0.0) {
        above = r;
        r -= std::max(0.5 * *d, min_step);
        if (r <= 0.0) {
            return Column{.height = -radius, .kind = Column::Kind::Open};
        }
        d = field.distance(dir * r);
        if (!d) {
            return std::unexpected{std::move(d.error())};
        }
    }
    double below = r;
    for (int i = 0; i < 10; ++i) {
        const double mid = 0.5 * (above + below);
        auto m = field.distance(dir * mid);
        if (!m) {
            return std::unexpected{std::move(m.error())};
        }
        (*m > 0.0 ? above : below) = mid;
    }
    const double ground = 0.5 * (above + below);
    auto material = ground_material(field, dir, ground);
    if (!material) {
        return std::unexpected{std::move(material.error())};
    }
    return Column{.height = ground - radius, .kind = Column::Kind::Ground, .material = *material};
}

struct Stop {
    double at = 0.0;
    image::Rgb colour;
};

image::Rgb ramp(std::span<const Stop> stops, double t) {
    if (t <= stops.front().at) {
        return stops.front().colour;
    }
    for (std::size_t i = 1; i < stops.size(); ++i) {
        const Stop& hi = stops[i];
        if (t <= hi.at) {
            const Stop& lo = stops[i - 1];
            const double f = (t - lo.at) / (hi.at - lo.at);
            const auto mix = [f](std::uint8_t a, std::uint8_t b) {
                return static_cast<std::uint8_t>(std::lround(a + (f * (b - a))));
            };
            return {.r = mix(lo.colour.r, hi.colour.r),
                    .g = mix(lo.colour.g, hi.colour.g),
                    .b = mix(lo.colour.b, hi.colour.b)};
        }
    }
    return stops.back().colour;
}

constexpr std::array<Stop, 3> sea{{
    {.at = 0.0, .colour = {.r = 120, .g = 170, .b = 210}},
    {.at = 0.4, .colour = {.r = 40, .g = 90, .b = 160}},
    {.at = 1.0, .colour = {.r = 10, .g = 25, .b = 70}},
}};
constexpr std::array<Stop, 5> land{{
    {.at = 0.0, .colour = {.r = 80, .g = 130, .b = 70}},
    {.at = 0.25, .colour = {.r = 150, .g = 150, .b = 90}},
    {.at = 0.5, .colour = {.r = 130, .g = 100, .b = 70}},
    {.at = 0.75, .colour = {.r = 150, .g = 145, .b = 140}},
    {.at = 1.0, .colour = {.r = 250, .g = 250, .b = 250}},
}};

image::Rgb shaded(image::Rgb c, double light) {
    const auto f = [light](std::uint8_t v) {
        return static_cast<std::uint8_t>(std::clamp(std::lround(v * light), 0L, 255L));
    };
    return {.r = f(c.r), .g = f(c.g), .b = f(c.b)};
}

double latitude(std::uint32_t y, std::uint32_t height) {
    return (0.5 - ((y + 0.5) / height)) * std::numbers::pi;
}

// The coarsest depth whose samples are no farther apart than `pixel_m`.
std::uint8_t depth_for(const terrain::ChunkLayout& layout, double pixel_m) {
    for (std::uint8_t d = 0; d <= layout.finest_depth(); ++d) {
        if (spatial::units_to_metres(layout.sample_spacing(d)) <= pixel_m) {
            return d;
        }
    }
    return layout.finest_depth();
}

// Traces every column, rows spread over `threads`, and tallies what was found into `map`.
Result<std::vector<Column>> trace_columns(ChunkSource& source, const terrain::ChunkLayout& layout,
                                          const MapSettings& settings, Map& map) {
    const std::uint32_t width = map.image.width();
    const std::uint32_t height = map.image.height();
    const double spacing_m = spatial::units_to_metres(layout.sample_spacing(map.depth));
    // Inside the octree along every direction, a sample short of its faces.
    const double top = (0.5 * spatial::units_to_metres(layout.frame().cell_edge(0))) - spacing_m;
    std::vector<Column> columns(static_cast<std::size_t>(width) * height);
    // Rows next to each other read the same chunks, so threads trace bands of rows, and the
    // bands traced at the same time lie a share of the map apart: each thread materializes its
    // own chunks rather than waiting on another's.
    const std::size_t bands =
        std::min<std::size_t>(resolve_threads(settings.threads) * bands_per_thread, height);
    std::vector<std::size_t> order;
    order.reserve(bands);
    for (std::size_t first = 0; first < bands_per_thread; ++first) {
        for (std::size_t band = first; band < bands; band += bands_per_thread) {
            order.push_back(band);
        }
    }
    auto traced = parallel_for(bands, settings.threads, "map", [&](std::size_t i) -> Status {
        const std::size_t band = order.at(i);
        StoredField field(layout, source, map.depth);
        for (std::size_t y = band * height / bands; y < (band + 1) * height / bands; ++y) {
            const dmath::SinCos lat =
                dmath::sincos(latitude(static_cast<std::uint32_t>(y), height));
            for (std::uint32_t x = 0; x < width; ++x) {
                const dmath::SinCos lon = dmath::sincos(
                    (((x + 0.5) / width) * 2.0 * std::numbers::pi) - std::numbers::pi);
                const Vec3 dir{.x = lat.cos * lon.cos, .y = lat.cos * lon.sin, .z = lat.sin};
                auto column = trace(field, dir, top, settings.radius_m);
                if (!column) {
                    return std::unexpected{std::move(column.error())};
                }
                columns.at((y * width) + x) = *column;
            }
        }
        return {};
    });
    if (!traced) {
        return std::unexpected{std::move(traced.error())};
    }
    map.lowest_m = std::numeric_limits<double>::infinity();
    map.highest_m = -std::numeric_limits<double>::infinity();
    for (const Column& column : columns) {
        switch (column.kind) {
        case Column::Kind::Open:
            ++map.open_columns;
            break;
        case Column::Kind::Buried:
            ++map.buried_columns;
            break;
        case Column::Kind::Ground:
            map.lowest_m = std::min(map.lowest_m, column.height);
            map.highest_m = std::max(map.highest_m, column.height);
            ++map.ground_materials[column.material];
            break;
        }
    }
    return columns;
}

// The sea by its depth and land by its ground's material, or by height where generation did not
// lay that material, lit by `lambert`.
image::Rgb colour_of(const Column& c, const MapSettings& settings, double lambert) {
    const double above_sea = c.height - settings.sea_level_m;
    if (above_sea < 0.0) {
        return shaded(ramp(sea, -above_sea / settings.relief_m), 0.85 + (0.15 * lambert));
    }
    const auto known = describe_material(c.material);
    const image::Rgb ground = known ? known->colour : ramp(land, above_sea / settings.relief_m);
    return shaded(ground, 0.45 + (0.75 * lambert));
}

// Colours the sea by its depth and land by its ground's material, or by height where generation
// did not lay that material, shaded by light from the north-west 45 degrees up; slopes come from
// neighbouring columns, wrapping in longitude. Columns without ground are magenta when open to
// the centre and yellow when buried to the top.
void paint(std::span<const Column> columns, const MapSettings& settings, double pixel_m,
           image::Image& image) {
    const std::uint32_t width = image.width();
    const std::uint32_t height = image.height();
    const Vec3 light = dmath::normalized(Vec3{.x = -1.0, .y = 1.0, .z = std::numbers::sqrt2});
    const auto at = [&](std::uint32_t x, std::uint32_t y) -> const Column& {
        return columns[(static_cast<std::size_t>(y) * width) + x];
    };
    for (std::uint32_t y = 0; y < height; ++y) {
        const double across = std::max(pixel_m * dmath::cos(latitude(y, height)), 1e-3 * pixel_m);
        const std::uint32_t up = y == 0 ? 0 : y - 1;
        const std::uint32_t down = y + 1 == height ? y : y + 1;
        for (std::uint32_t x = 0; x < width; ++x) {
            const Column& c = at(x, y);
            image::Rgb& out = image.at(x, y);
            if (c.kind != Column::Kind::Ground) {
                out = c.kind == Column::Kind::Open ? image::Rgb{.r = 255, .g = 0, .b = 255}
                                                   : image::Rgb{.r = 255, .g = 255, .b = 0};
                continue;
            }
            const std::uint32_t west = x == 0 ? width - 1 : x - 1;
            const std::uint32_t east = x + 1 == width ? 0 : x + 1;
            const double dx = (at(east, y).height - at(west, y).height) / (2.0 * across);
            const double dy = (at(x, up).height - at(x, down).height) / ((down - up) * pixel_m);
            const Vec3 normal = dmath::normalized(Vec3{.x = -dx, .y = -dy, .z = 1.0});
            const double lambert = std::max(dmath::dot(normal, light), 0.0);
            out = colour_of(c, settings, lambert);
        }
    }
}

} // namespace

Result<Map> render_map(terrain_store::TerrainStore& store, OperationCache& operations,
                       const MapSettings& settings) {
    if (settings.width < 2 || settings.width % 2 != 0 || !(settings.radius_m > 0.0) ||
        !(settings.relief_m > 0.0) || !std::isfinite(settings.sea_level_m)) {
        return make_error(ErrorCode::InvalidArgument,
                          "a map needs an even width of at least 2, a radius and a relief");
    }
    auto image = image::Image::create(settings.width, settings.width / 2);
    if (!image) {
        return std::unexpected{std::move(image.error())};
    }
    const auto& layout = store.layout();
    const double pixel_m = 2.0 * std::numbers::pi * settings.radius_m / settings.width;
    Map map{
        .image = std::move(*image), .depth = depth_for(layout, pixel_m), .ground_materials = {}};
    ChunkSource source(store, operations, chunks_kept);
    auto columns = trace_columns(source, layout, settings, map);
    if (!columns) {
        return std::unexpected{std::move(columns.error())};
    }
    paint(*columns, settings, pixel_m, map.image);
    const ChunkSource::Stats loaded = source.stats();
    map.chunks = loaded.loads;
    log::info(channel(),
              "map {}x{} from depth {} ({:.1f} m samples): {} chunks, ground {:.1f} to {:.1f} m, "
              "{} open and {} buried columns; {} waits for another thread's chunk",
              map.image.width(), map.image.height(), map.depth,
              spatial::units_to_metres(layout.sample_spacing(map.depth)), map.chunks, map.lowest_m,
              map.highest_m, map.open_columns, map.buried_columns, loaded.waits);
    return map;
}

} // namespace ws::world
