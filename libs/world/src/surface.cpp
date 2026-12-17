#include <ws/world/surface.hpp>

#include <ws/core/parallel.hpp>
#include <ws/dmath/math.hpp>
#include <ws/spatial/units.hpp>
#include <ws/world/generation.hpp>
#include <ws/world/materials.hpp>

#include <algorithm>
#include <cmath>
#include <format>
#include <mutex>
#include <numbers>
#include <optional>
#include <utility>

namespace ws::world {

using dmath::Vec3;

namespace {

// The depth whose cells have edges of `size` metres.
Result<std::uint8_t> depth_for(const spatial::OctreeFrame& frame, double size) {
    for (std::uint8_t d = 0; d <= frame.leaf_depth(); ++d) {
        if (spatial::units_to_metres(frame.cell_edge(d)) == size) {
            return d;
        }
    }
    return make_error(ErrorCode::InvalidArgument,
                      std::format("no cell of the planet's octree has edges of {} m", size));
}

} // namespace

PlanetSurface::PlanetSurface(terrain_store::TerrainStore& store, model::Evaluator field,
                             surface::PatchSource source, std::uint8_t depth,
                             std::uint64_t generated_through) noexcept
    : store_(&store), field_(std::move(field)), source_(std::move(source)), depth_(depth),
      generated_through_(generated_through) {}

Result<PlanetSurface> PlanetSurface::open(terrain_store::TerrainStore& store, OperationCache& cache,
                                          const SurfaceSettings& settings) {
    if (!(settings.edge_m > 0.0) || !std::isfinite(settings.edge_m)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("ground cannot be made of {} m facets", settings.edge_m));
    }
    const spatial::OctreeFrame& frame = store.planet().frame;
    auto depth = depth_for(frame, settings.patch_size_m);
    if (!depth) {
        return std::unexpected{std::move(depth.error())};
    }
    auto record = generation_record(store);
    if (!record) {
        return std::unexpected{std::move(record.error())};
    }
    auto generation = decode_generation(*record);
    if (!generation) {
        return std::unexpected{std::move(generation.error())};
    }
    auto through = world::generated_through(store);
    if (!through) {
        return std::unexpected{std::move(through.error())};
    }

    auto headers = store.edit_headers_overlapping(frame.root_box(), 0);
    if (!headers) {
        return std::unexpected{std::move(headers.error())};
    }
    std::erase_if(*headers, [&](const auto& h) { return h.sequence > *through; });
    auto ops = cache.operations(store, *headers);
    if (!ops) {
        return std::unexpected{std::move(ops.error())};
    }
    // Edits reach into the planet, so the field runs from its centre to the octree's corners.
    const double reach = spatial::units_to_metres(frame.cell_edge(0)) * std::numbers::sqrt3 / 2.0;
    model::Evaluator field(*ops,
                           model::Sector{.axis = {.z = 1.0},
                                         .cone = std::numbers::pi,
                                         .radii = {.lo = 0.0, .hi = reach}},
                           settings.edge_m);

    auto lattice = geodesic::Lattice::create(
        geodesic::Lattice::level_for(settings.edge_m / generation->radius_m));
    if (!lattice) {
        return std::unexpected{std::move(lattice.error())};
    }
    auto source =
        surface::PatchSource::create(store, field, *lattice,
                                     {.recipe = surface::patch_recipe(*record, lattice->level()),
                                      .generated_through = *through,
                                      .edit_edge = settings.edge_m});
    if (!source) {
        return std::unexpected{std::move(source.error())};
    }
    return PlanetSurface(store, std::move(field), std::move(*source), *depth, *through);
}

Result<surface::Patch> PlanetSurface::patch(spatial::CellKey key) {
    if (key.depth() != depth_) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("{} is no patch: patches are cells of depth {}", key.to_string(), depth_));
    }
    return source_.ground(key);
}

Result<std::vector<surface::Patch>> PlanetSurface::patches(std::span<const spatial::CellKey> keys,
                                                           unsigned threads) {
    for (const spatial::CellKey key : keys) {
        if (key.depth() != depth_) {
            return make_error(ErrorCode::InvalidArgument,
                              std::format("{} is no patch: patches are cells of depth {}",
                                          key.to_string(), depth_));
        }
    }
    // A source per thread, each taken from the pool for one patch at a time.
    const std::size_t count = std::min<std::size_t>(resolve_threads(threads), keys.size());
    std::vector<surface::PatchSource> idle;
    idle.reserve(count);
    for (std::size_t n = 0; n < count; ++n) {
        auto source = source_.another();
        if (!source) {
            return std::unexpected{std::move(source.error())};
        }
        idle.push_back(std::move(*source));
    }
    std::mutex pool;
    std::vector<surface::Patch> out(keys.size());
    Status built = parallel_for(keys.size(), threads, "patches", [&](std::size_t i) -> Status {
        std::optional<surface::PatchSource> source;
        {
            const std::scoped_lock lock{pool};
            if (idle.empty()) {
                return make_error(ErrorCode::Unknown, "more patches built at once than sources");
            }
            source.emplace(std::move(idle.back()));
            idle.pop_back();
        }
        auto patch = source->ground(keys[i]);
        {
            const std::scoped_lock lock{pool};
            idle.push_back(std::move(*source));
        }
        if (!patch) {
            return std::unexpected{std::move(patch.error())};
        }
        out[i] = std::move(*patch);
        return {};
    });
    for (const surface::PatchSource& source : idle) {
        elsewhere_ += source.counters();
    }
    if (!built) {
        return std::unexpected{std::move(built.error())};
    }
    return out;
}

surface::PatchSource::Counters PlanetSurface::counters() const noexcept {
    surface::PatchSource::Counters total = source_.counters();
    total += elsewhere_;
    return total;
}

Result<surface::LodSource> PlanetSurface::lod(const mesh::ClusterLodOptions& options,
                                              unsigned threads) {
    return surface::LodSource::create(
        *store_, source_,
        {.recipe = surface::lod_recipe(source_.settings().recipe, options),
         .options = options,
         .patch_depth = depth_,
         .threads = threads});
}

Result<Vec3> PlanetSurface::ground_point(const Vec3& direction) const {
    const double length = dmath::length(direction);
    if (!(length > 0.0) || !std::isfinite(length)) {
        return make_error(ErrorCode::InvalidArgument, "the ground lies along no direction");
    }
    const Vec3 d = direction * (1.0 / length);
    const auto radius = field_.ground(d);
    if (!radius) {
        return make_error(ErrorCode::NotFound,
                          "the ground along that direction is no single height");
    }
    return d * *radius;
}

Result<std::vector<spatial::CellKey>> PlanetSurface::cells_around(const Vec3& point,
                                                                  double extent) const {
    const spatial::OctreeFrame& frame = store_->planet().frame;
    const Vec3 half{.x = extent, .y = extent, .z = extent};
    // Metres about the planet's centre, to positions in the world.
    const auto place = [&](const Vec3& metres) -> std::optional<spatial::WorldPos> {
        const auto offset = spatial::offset_from_metres(metres);
        if (!offset) {
            return std::nullopt;
        }
        return spatial::try_translate(frame.centre(), *offset);
    };
    const auto low = place(point - half);
    const auto high = place(point + half);
    if (!low || !high) {
        return make_error(ErrorCode::OutOfRange, "the region lies outside the world");
    }
    const auto span = frame.overlapping({.min = *low, .max = *high}, depth_);
    if (!span) {
        return make_error(ErrorCode::OutOfRange, "the region lies outside the planet's octree");
    }
    return span->keys();
}

Result<surface::Exported> export_ground(PlanetSurface& surface, const Vec3& direction,
                                        double extent, unsigned threads) {
    if (!(extent > 0.0) || !std::isfinite(extent)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("no ground lies within {} m", extent));
    }
    auto origin = surface.ground_point(direction);
    if (!origin) {
        return std::unexpected{std::move(origin.error())};
    }
    auto cells = surface.cells_around(*origin, extent);
    if (!cells) {
        return std::unexpected{std::move(cells.error())};
    }
    auto built = surface.patches(*cells, threads);
    if (!built) {
        return std::unexpected{std::move(built.error())};
    }
    std::vector<mesh::TriangleMesh> patches;
    patches.reserve(built->size());
    for (surface::Patch& patch : *built) {
        if (!patch.ground.triangles.empty()) {
            patches.push_back(std::move(patch.ground));
        }
    }
    // Materials generation never lays down, such as those of edits, in magenta.
    const surface::Palette palette = [](mesh::MaterialId material) -> surface::Colour {
        const auto known = describe_material(material);
        if (!known) {
            return {255, 0, 255};
        }
        return {known->colour.r, known->colour.g, known->colour.b};
    };
    return surface::export_ply(patches, *origin, palette);
}

} // namespace ws::world

namespace ws::world {

namespace {

// A 1080-line screen seeing 60 degrees from top to bottom: pixels per metre one metre away.
constexpr double screen_pixels_per_unit = 540.0 / std::numbers::inv_sqrt3;
// Errors under half a pixel never show.
constexpr double screen_pixel_error = 0.5;

// Full detail green, through yellow, to the coarsest red.
surface::Colour level_colour(std::uint32_t level, std::uint32_t top) {
    const double t = std::min(1.0, static_cast<double>(level) / static_cast<double>(top + 1));
    const auto channel = [](double v) { return static_cast<std::uint8_t>(std::lround(v)); };
    if (t < 0.5) {
        return {channel(40.0 + (430.0 * t)), 200, 60};
    }
    return {255, channel(200.0 - (300.0 * (t - 0.5))), 60};
}

} // namespace

Result<LodExport> export_lod(PlanetSurface& surface, const Vec3& direction, double extent,
                             double eye_height, unsigned threads) {
    if (!(extent > 0.0) || !std::isfinite(extent) || !(eye_height > 0.0) ||
        !std::isfinite(eye_height)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("no view of {} m from {} m up", extent, eye_height));
    }
    auto origin = surface.ground_point(direction);
    if (!origin) {
        return std::unexpected{std::move(origin.error())};
    }
    const mesh::ClusterLodOptions options{};
    // The coarsest level whose cells span the region twice over, so few groups cover it.
    LodExport out;
    double size = options.group_size;
    while (size < 2.0 * extent) {
        size *= std::numbers::sqrt2;
        ++out.top;
    }
    // Patches the groups are built from, made on many threads before the groups need them.
    auto cells = surface.cells_around(*origin, extent + size);
    if (!cells) {
        return std::unexpected{std::move(cells.error())};
    }
    if (auto built = surface.patches(*cells, threads); !built) {
        return std::unexpected{std::move(built.error())};
    }
    auto lod = surface.lod(options, threads);
    if (!lod) {
        return std::unexpected{std::move(lod.error())};
    }
    const Vec3 half{.x = extent, .y = extent, .z = extent};
    const mesh::View view{.eye = *origin + (dmath::normalized(*origin) * eye_height),
                          .pixels_per_unit = screen_pixels_per_unit,
                          .pixel_error = screen_pixel_error};
    auto drawn = lod->select(view, out.top, {.min = *origin - half, .max = *origin + half});
    if (!drawn) {
        return std::unexpected{std::move(drawn.error())};
    }
    std::vector<mesh::TriangleMesh> meshes;
    meshes.reserve(drawn->size());
    for (surface::DrawnCluster& d : *drawn) {
        if (out.triangles_by_level.size() <= d.ref.level) {
            out.triangles_by_level.resize(d.ref.level + 1, 0);
        }
        out.triangles_by_level[d.ref.level] += d.cluster.mesh.triangles.size();
        // Coloured by level: the level stands in for the material.
        for (mesh::Triangle& t : d.cluster.mesh.triangles) {
            t.material = static_cast<mesh::MaterialId>(d.ref.level);
        }
        meshes.push_back(std::move(d.cluster.mesh));
    }
    out.full_triangles = 0;
    auto full = lod->select({.eye = view.eye, .pixels_per_unit = 1e30, .pixel_error = 0.5},
                                  out.top, {.min = *origin - half, .max = *origin + half});
    if (!full) {
        return std::unexpected{std::move(full.error())};
    }
    for (const surface::DrawnCluster& d : *full) {
        out.full_triangles += d.cluster.mesh.triangles.size();
    }
    const std::uint32_t top = out.top;
    auto file = surface::export_ply(
        meshes, *origin, [top](mesh::MaterialId level) { return level_colour(level, top); });
    if (!file) {
        return std::unexpected{std::move(file.error())};
    }
    out.file = std::move(*file);
    out.groups = lod->counters();
    return out;
}

} // namespace ws::world
