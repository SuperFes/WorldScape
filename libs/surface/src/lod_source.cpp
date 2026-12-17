#include <ws/surface/lod_source.hpp>

#include <ws/core/parallel.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/spatial/units.hpp>

#include <algorithm>
#include <bit>
#include <format>
#include <utility>

namespace ws::surface {

namespace {

// Centres land on a cell's side only to within rounding: look this much (metres) past it.
constexpr double margin_m = 1e-3;
// Far beyond any real request; stops a fault from looping forever.
constexpr std::size_t max_rounds = std::size_t{1} << 16;

mesh::GroupCell
cell_of(const std::tuple<std::uint32_t, std::int64_t, std::int64_t, std::int64_t>& key) {
    return {std::get<1>(key), std::get<2>(key), std::get<3>(key)};
}

std::tuple<std::uint32_t, std::int64_t, std::int64_t, std::int64_t>
key_of(std::uint32_t level, const mesh::GroupCell& cell) {
    return {level, cell[0], cell[1], cell[2]};
}

mesh::BoxBounds grown(const mesh::BoxBounds& box, double by) {
    const dmath::Vec3 d{.x = by, .y = by, .z = by};
    return {.min = box.min - d, .max = box.max + d};
}

spatial::WorldBox unite(const spatial::WorldBox& a, const spatial::WorldBox& b) {
    return {.min = {.x = std::min(a.min.x, b.min.x),
                    .y = std::min(a.min.y, b.min.y),
                    .z = std::min(a.min.z, b.min.z)},
            .max = {.x = std::max(a.max.x, b.max.x),
                    .y = std::max(a.max.y, b.max.y),
                    .z = std::max(a.max.z, b.max.z)}};
}

// Metres from the planet's centre to the world's units, a unit past each side so rounding never
// leaves a patch out.
Result<spatial::WorldBox> world_box(const spatial::OctreeFrame& frame, const mesh::BoxBounds& box) {
    const auto place = [&](const dmath::Vec3& metres) -> std::optional<spatial::WorldPos> {
        const auto offset = spatial::offset_from_metres(metres);
        if (!offset) {
            return std::nullopt;
        }
        return spatial::try_translate(frame.centre(), *offset);
    };
    const auto low = place(box.min);
    const auto high = place(box.max);
    if (!low || !high) {
        return make_error(ErrorCode::OutOfRange, "a group's cell lies outside the world");
    }
    return spatial::WorldBox{.min = {.x = low->x - 1, .y = low->y - 1, .z = low->z - 1},
                             .max = {.x = high->x + 1, .y = high->y + 1, .z = high->z + 1}};
}

std::uint64_t hash_members(std::span<const ClusterRef> refs,
                           std::span<const mesh::Cluster> clusters) {
    std::uint64_t h = hash_clusters(clusters);
    for (const ClusterRef& r : refs) {
        h = dmath::hash(h, r.level, r.place[0], r.place[1], r.place[2], r.index);
    }
    return h;
}

} // namespace

struct LodSource::Gathered {
    std::vector<ClusterRef> refs;
    std::vector<mesh::Cluster> clusters;
    spatial::WorldBox reach;
};

std::uint64_t lod_recipe(std::uint64_t patch_recipe,
                         const mesh::ClusterLodOptions& options) noexcept {
    return dmath::hash(patch_recipe, lod_builder_version, options.max_triangles,
                       options.max_vertices, std::bit_cast<std::uint64_t>(options.group_size),
                       options.reference_depth, std::bit_cast<std::uint32_t>(options.normal_weight),
                       std::bit_cast<std::uint64_t>(options.measure.absolute_tolerance),
                       std::bit_cast<std::uint64_t>(options.measure.relative_tolerance));
}

LodSource::LodSource(terrain_store::TerrainStore& store, PatchSource& patches,
                     const Settings& settings, std::uint64_t sequence, zstd::Compressor compressor,
                     zstd::Decompressor decompressor) noexcept
    : store_(&store), patches_(&patches), settings_(settings), sequence_(sequence),
      compressor_(std::move(compressor)), decompressor_(std::move(decompressor)) {}

Result<LodSource> LodSource::create(terrain_store::TerrainStore& store, PatchSource& patches,
                                    const Settings& settings) {
    if (settings.patch_depth > store.planet().frame.leaf_depth()) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("patches of depth {} are finer than the planet's leaves",
                                      settings.patch_depth));
    }
    auto sequence = store.latest_edit_sequence();
    if (!sequence) {
        return std::unexpected{std::move(sequence.error())};
    }
    auto compressor = zstd::Compressor::create();
    if (!compressor) {
        return std::unexpected{std::move(compressor.error())};
    }
    auto decompressor = zstd::Decompressor::create();
    if (!decompressor) {
        return std::unexpected{std::move(decompressor.error())};
    }
    return LodSource{
        store, patches, settings, *sequence, std::move(*compressor), std::move(*decompressor)};
}

Result<LodGroup> LodSource::group(std::uint32_t level, const mesh::GroupCell& cell) {
    const Key key = key_of(level, cell);
    if (Status done = ensure({key}); !done) {
        return std::unexpected{std::move(done).error()};
    }
    return groups_.at(key);
}

Status LodSource::ensure(const std::vector<Key>& wanted) {
    std::set<Key> pending(wanted.begin(), wanted.end());
    for (std::size_t round = 0;; ++round) {
        std::erase_if(pending, [&](const Key& k) { return groups_.contains(k); });
        if (pending.empty()) {
            return {};
        }
        if (round > max_rounds) {
            return make_error(ErrorCode::Unknown, "level of detail kept asking for more groups");
        }
        std::vector<Job> jobs;
        std::set<Key> next;
        if (Status planned = plan(pending, jobs, next); !planned) {
            return planned;
        }
        if (jobs.empty() && next == pending) {
            return make_error(ErrorCode::Unknown, "level of detail groups wait on one another");
        }
        if (Status done = run(jobs); !done) {
            return done;
        }
        pending = std::move(next);
    }
}

// Every group whose inputs are all there is read or made ready; the rest wait, with what they
// lack, for the next round. Lower levels come first, so each round settles at least one.
Status LodSource::plan(const std::set<Key>& pending, std::vector<Job>& jobs, std::set<Key>& next) {
    for (const Key& key : pending) {
        if (looked_up_.insert(key).second) {
            auto read = try_stored(key);
            if (!read) {
                return std::unexpected{std::move(read).error()};
            }
            if (*read) {
                continue;
            }
        }
        Missing missing;
        auto job = prepare(key, missing);
        if (!job) {
            return std::unexpected{std::move(job).error()};
        }
        if (*job) {
            jobs.push_back(std::move(**job));
            continue;
        }
        next.insert(key);
        for (const Key& m : missing) {
            if (!groups_.contains(m)) {
                next.insert(m);
            }
        }
    }
    return {};
}

Result<bool> LodSource::try_stored(const Key& key) {
    auto stored = store_->get_lod_group(std::get<0>(key), cell_of(key));
    if (!stored) {
        return std::unexpected{std::move(stored).error()};
    }
    if (!*stored) {
        return false;
    }
    if ((*stored)->recipe != settings_.recipe) {
        ++counters_.stale;
        return false;
    }
    auto decoded = decode_lod_group((*stored)->data, decompressor_);
    if (!decoded) {
        return std::unexpected{std::move(decoded).error()};
    }
    auto changed = edited(decoded->reach, (*stored)->edit_sequence);
    if (!changed) {
        return std::unexpected{std::move(changed).error()};
    }
    if (*changed) {
        ++counters_.stale;
        stale_.insert_or_assign(key, std::move(*decoded));
        return false;
    }
    ++counters_.read;
    groups_.insert_or_assign(key, std::move(*decoded));
    return true;
}

Result<bool> LodSource::edited(const spatial::WorldBox& reach, std::uint64_t after) {
    if (after >= sequence_) {
        return false;
    }
    auto headers = store_->edit_headers_overlapping(reach, after);
    if (!headers) {
        return std::unexpected{std::move(headers).error()};
    }
    return std::ranges::any_of(
        *headers, [&](const terrain_store::EditHeader& h) { return h.sequence <= sequence_; });
}

Result<std::optional<LodSource::Job>> LodSource::prepare(const Key& key, Missing& missing) {
    Gathered gathered;
    auto complete = gather(key, gathered, missing);
    if (!complete) {
        return std::unexpected{std::move(complete).error()};
    }
    if (!*complete) {
        return std::nullopt;
    }
    const std::uint32_t level = std::get<0>(key);
    Job job{.key = key,
            .out = {.level = level,
                    .cell = cell_of(key),
                    .members = std::move(gathered.refs),
                    .inputs = 0,
                    .simplified = false,
                    .made = {},
                    .error = 0.0,
                    .bounds = {},
                    .reach = gathered.reach},
            .members = {},
            .reference = {},
            .simplify = false,
            .result = {}};
    job.out.inputs = hash_members(job.out.members, gathered.clusters);
    const auto stale = stale_.find(key);
    if (stale != stale_.end() && stale->second.inputs == job.out.inputs &&
        stale->second.members == job.out.members) {
        job.out.simplified = stale->second.simplified;
        job.out.made = std::move(stale->second.made);
        job.out.error = stale->second.error;
        job.out.bounds = stale->second.bounds;
        ++counters_.kept;
        return job;
    }
    if (job.out.members.empty()) {
        return job;
    }
    const std::uint32_t depth = settings_.options.reference_depth;
    const std::uint32_t reference_level = level + 1 > depth ? level + 1 - depth : 0;
    auto reference = descendants(job.out.members, reference_level, missing);
    if (!reference) {
        return std::unexpected{std::move(reference).error()};
    }
    if (!missing.empty()) {
        return std::nullopt;
    }
    job.members = std::move(gathered.clusters);
    job.reference = std::move(*reference);
    job.simplify = true;
    return job;
}

Status LodSource::run(std::vector<Job>& jobs) {
    // Simplifying is the costly part and depends on nothing but the job, so it alone spreads.
    Status simplified = parallel_for(jobs.size(), settings_.threads, "lod", [&](std::size_t i) {
        Job& job = jobs[i];
        if (job.simplify) {
            job.result = mesh::simplify_group(job.members, job.reference, settings_.options);
        }
        return Status{};
    });
    if (!simplified) {
        return simplified;
    }
    for (Job& job : jobs) {
        if (Status done = finish(job); !done) {
            return done;
        }
    }
    return {};
}

Status LodSource::finish(Job& job) {
    LodGroup& out = job.out;
    if (job.simplify) {
        if (!job.result) {
            return std::unexpected{std::move(job.result).error()};
        }
        if (job.result->simplified) {
            out.simplified = true;
            out.made = std::move(job.result->clusters);
            out.error = job.result->error;
            out.bounds = job.result->bounds;
        }
        ++counters_.built;
    }
    auto encoded = encode_lod_group(out, compressor_);
    if (!encoded) {
        return std::unexpected{std::move(encoded).error()};
    }
    if (Status put = store_->put_lod_group({.level = out.level,
                                            .cell = out.cell,
                                            .recipe = settings_.recipe,
                                            .edit_sequence = sequence_,
                                            .data = std::move(*encoded)});
        !put) {
        return put;
    }
    stale_.erase(job.key);
    groups_.insert_or_assign(job.key, std::move(out));
    return {};
}

Result<bool> LodSource::gather(const Key& key, Gathered& out, Missing& missing) {
    const std::uint32_t level = std::get<0>(key);
    const mesh::BoxBounds box =
        grown(mesh::group_cell_box(level, cell_of(key), settings_.options), margin_m);
    auto near = ground_near(box);
    if (!near) {
        return std::unexpected{std::move(near).error()};
    }
    out.reach = near->reach;
    if (!near->ground) {
        return true;
    }
    if (level == 0) {
        if (Status done = gather_patches(key, box, out); !done) {
            return std::unexpected{std::move(done).error()};
        }
        return true;
    }
    return gather_lower(key, box, out, missing);
}

Status LodSource::gather_patches(const Key& key, const mesh::BoxBounds& box, Gathered& out) {
    auto wb = world_box(store_->planet().frame, box);
    if (!wb) {
        return std::unexpected{std::move(wb).error()};
    }
    const auto span = store_->planet().frame.overlapping(*wb, settings_.patch_depth);
    if (!span) {
        return {};
    }
    for (const spatial::CellKey& k : span->keys()) {
        const spatial::CellCoord c = k.coord();
        const std::array<std::int64_t, 3> place{static_cast<std::int64_t>(c.x),
                                                static_cast<std::int64_t>(c.y),
                                                static_cast<std::int64_t>(c.z)};
        auto clusters = patch_clusters(place);
        if (!clusters) {
            return std::unexpected{std::move(clusters).error()};
        }
        for (std::size_t i = 0; i < (*clusters)->size(); ++i) {
            const mesh::Cluster& cluster = (**clusters)[i];
            if (mesh::group_cell(cluster.bounds, 0, settings_.options) == cell_of(key)) {
                out.refs.push_back(
                    {.level = 0, .place = place, .index = static_cast<std::uint32_t>(i)});
                out.clusters.push_back(cluster);
            }
        }
    }
    return {};
}

Result<std::vector<LodSource::Key>> LodSource::cells_with_ground(std::uint32_t level,
                                                                 const mesh::BoxBounds& box) {
    std::vector<Key> out;
    for (const Key& k : cells_meeting(level, box)) {
        auto near = ground_near(
            grown(mesh::group_cell_box(level, cell_of(k), settings_.options), margin_m));
        if (!near) {
            return std::unexpected{std::move(near).error()};
        }
        if (near->ground) {
            out.push_back(k);
        }
    }
    return out;
}

Result<bool> LodSource::gather_lower(const Key& key, const mesh::BoxBounds& box, Gathered& out,
                                     Missing& missing) {
    const std::uint32_t level = std::get<0>(key);
    const mesh::GroupCell cell = cell_of(key);
    auto lower = cells_with_ground(level - 1, box);
    if (!lower) {
        return std::unexpected{std::move(lower).error()};
    }
    for (const Key& k : *lower) {
        if (!groups_.contains(k)) {
            missing.push_back(k);
        }
    }
    if (!missing.empty()) {
        return false;
    }
    for (const Key& k : *lower) {
        const LodGroup& g = groups_.at(k);
        out.reach = unite(out.reach, g.reach);
        if (g.simplified) {
            if (mesh::group_cell(g.bounds, level, settings_.options) != cell) {
                continue;
            }
            for (std::size_t i = 0; i < g.made.size(); ++i) {
                out.refs.push_back(
                    {.level = level, .place = g.cell, .index = static_cast<std::uint32_t>(i)});
                out.clusters.push_back(g.made[i]);
            }
            continue;
        }
        // Members that did not simplify go up as they are.
        for (const ClusterRef& m : g.members) {
            auto found = find(m, missing);
            if (!found) {
                return std::unexpected{std::move(found).error()};
            }
            if (*found != nullptr &&
                mesh::group_cell((*found)->bounds, level, settings_.options) == cell) {
                out.refs.push_back(m);
                out.clusters.push_back(**found);
            }
        }
    }
    return missing.empty();
}

Result<std::vector<mesh::Cluster>> LodSource::descendants(const std::vector<ClusterRef>& members,
                                                          std::uint32_t level, Missing& missing) {
    std::vector<ClusterRef> pending = members;
    std::set<ClusterRef> found;
    while (!pending.empty()) {
        const ClusterRef r = pending.back();
        pending.pop_back();
        if (r.level <= level) {
            found.insert(r);
            continue;
        }
        const Key maker = key_of(r.level - 1, r.place);
        const auto g = groups_.find(maker);
        if (g == groups_.end()) {
            missing.push_back(maker);
            continue;
        }
        pending.insert(pending.end(), g->second.members.begin(), g->second.members.end());
    }
    std::vector<mesh::Cluster> out;
    if (!missing.empty()) {
        return out;
    }
    out.reserve(found.size());
    for (const ClusterRef& r : found) {
        auto cluster = find(r, missing);
        if (!cluster) {
            return std::unexpected{std::move(cluster).error()};
        }
        if (*cluster != nullptr) {
            out.push_back(**cluster);
        }
    }
    return out;
}

Result<const mesh::Cluster*> LodSource::find(const ClusterRef& ref, Missing& missing) {
    if (ref.level == 0) {
        auto clusters = patch_clusters(ref.place);
        if (!clusters) {
            return std::unexpected{std::move(clusters).error()};
        }
        if (ref.index >= (*clusters)->size()) {
            return make_error(ErrorCode::Corrupt,
                              std::format("a group names cluster {} of a patch with {}", ref.index,
                                          (*clusters)->size()));
        }
        return &(**clusters)[ref.index];
    }
    const Key maker = key_of(ref.level - 1, ref.place);
    const auto g = groups_.find(maker);
    if (g == groups_.end()) {
        missing.push_back(maker);
        return nullptr;
    }
    if (ref.index >= g->second.made.size()) {
        return make_error(ErrorCode::Corrupt,
                          std::format("a group names cluster {} of a level {} group that made {}",
                                      ref.index, ref.level - 1, g->second.made.size()));
    }
    return &g->second.made[ref.index];
}

Result<const std::vector<mesh::Cluster>*>
LodSource::patch_clusters(const std::array<std::int64_t, 3>& place) {
    if (const auto known = patch_clusters_.find(place); known != patch_clusters_.end()) {
        return &known->second;
    }
    const auto key =
        std::ranges::any_of(place, [](std::int64_t v) { return v < 0; })
            ? std::nullopt
            : spatial::CellKey::from_coord({.depth = settings_.patch_depth,
                                            .x = static_cast<std::uint64_t>(place[0]),
                                            .y = static_cast<std::uint64_t>(place[1]),
                                            .z = static_cast<std::uint64_t>(place[2])});
    if (!key) {
        return make_error(ErrorCode::Corrupt, "a cluster names a patch outside the planet");
    }
    auto patch = patches_->ground(*key);
    if (!patch) {
        return std::unexpected{std::move(patch).error()};
    }
    std::vector<mesh::Cluster> clusters;
    if (!patch->ground.triangles.empty()) {
        auto split = mesh::split_into_clusters(patch->ground, settings_.options);
        if (!split) {
            return std::unexpected{std::move(split).error()};
        }
        clusters = std::move(*split);
    }
    ++counters_.patches;
    return &patch_clusters_.emplace(place, std::move(clusters)).first->second;
}

Result<LodSource::Near> LodSource::ground_near(const mesh::BoxBounds& box) {
    auto wb = world_box(store_->planet().frame, box);
    if (!wb) {
        return std::unexpected{std::move(wb).error()};
    }
    Near out{.ground = false, .reach = *wb};
    const spatial::OctreeFrame& frame = store_->planet().frame;
    const auto span = frame.overlapping(*wb, settings_.patch_depth);
    if (!span) {
        return out;
    }
    for (const spatial::CellKey& k : span->keys()) {
        out.reach = unite(out.reach, frame.bounds(k));
        const spatial::CellCoord c = k.coord();
        auto clusters =
            patch_clusters({static_cast<std::int64_t>(c.x), static_cast<std::int64_t>(c.y),
                            static_cast<std::int64_t>(c.z)});
        if (!clusters) {
            return std::unexpected{std::move(clusters).error()};
        }
        out.ground = out.ground || !(*clusters)->empty();
    }
    return out;
}

std::vector<LodSource::Key> LodSource::cells_meeting(std::uint32_t level,
                                                     const mesh::BoxBounds& box) const {
    const mesh::GroupCell low =
        mesh::group_cell({.centre = box.min, .radius = 0.0}, level, settings_.options);
    const mesh::GroupCell high =
        mesh::group_cell({.centre = box.max, .radius = 0.0}, level, settings_.options);
    std::vector<Key> out;
    for (std::int64_t x = low[0]; x <= high[0]; ++x) {
        for (std::int64_t y = low[1]; y <= high[1]; ++y) {
            for (std::int64_t z = low[2]; z <= high[2]; ++z) {
                out.push_back(key_of(level, {x, y, z}));
            }
        }
    }
    return out;
}

Result<std::vector<DrawnCluster>> LodSource::select(const mesh::View& view, std::uint32_t top,
                                                    const mesh::BoxBounds& region) {
    auto found_tops = cells_with_ground(top, region);
    if (!found_tops) {
        return std::unexpected{std::move(found_tops).error()};
    }
    const std::vector<Key>& tops = *found_tops;
    if (Status done = ensure(tops); !done) {
        return std::unexpected{std::move(done).error()};
    }
    std::vector<ClusterRef> pending;
    for (const Key& k : tops) {
        const LodGroup& g = groups_.at(k);
        if (!g.simplified) {
            pending.insert(pending.end(), g.members.begin(), g.members.end());
            continue;
        }
        for (std::size_t i = 0; i < g.made.size(); ++i) {
            pending.push_back(
                {.level = top + 1, .place = g.cell, .index = static_cast<std::uint32_t>(i)});
        }
    }
    // A cluster too coarse for the view gives way to the members of the group that made it; its
    // siblings share its error and bounds, so they give way too and the group is opened once.
    std::set<Key> opened;
    std::vector<DrawnCluster> out;
    while (!pending.empty()) {
        const ClusterRef r = pending.back();
        Missing missing;
        auto found = find(r, missing);
        if (!found) {
            return std::unexpected{std::move(found).error()};
        }
        if (*found == nullptr) {
            if (Status done = ensure(missing); !done) {
                return std::unexpected{std::move(done).error()};
            }
            continue;
        }
        pending.pop_back();
        const mesh::Cluster& cluster = **found;
        if (r.level == 0 || mesh::close_enough(cluster.error, cluster.bounds, view)) {
            out.push_back({.ref = r, .cluster = cluster});
            continue;
        }
        const Key maker = key_of(r.level - 1, r.place);
        if (opened.insert(maker).second) {
            const auto& members = groups_.at(maker).members;
            pending.insert(pending.end(), members.begin(), members.end());
        }
    }
    std::ranges::sort(out, {}, &DrawnCluster::ref);
    return out;
}

} // namespace ws::surface
