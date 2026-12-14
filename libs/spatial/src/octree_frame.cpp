#include <ws/spatial/octree_frame.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <format>

namespace ws::spatial {

namespace {

std::int64_t pow2(unsigned exponent) noexcept {
    return std::int64_t{1} << exponent;
}

bool positive_finite(double v) noexcept {
    return std::isfinite(v) && v > 0.0;
}

} // namespace

OctreeFrame::OctreeFrame(WorldPos centre, std::uint8_t root_exponent, std::uint8_t leaf_depth,
                         WorldBox root_box) noexcept
    : centre_(centre), root_exponent_(root_exponent), leaf_depth_(leaf_depth), root_box_(root_box) {
}

Result<OctreeFrame> OctreeFrame::create(WorldPos centre, std::uint8_t root_exponent,
                                        std::uint8_t leaf_depth) {
    if (root_exponent < 1 || root_exponent > max_root_exponent) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("octree root exponent {} is outside [1, {}]", root_exponent,
                                      max_root_exponent));
    }
    const auto deepest = std::min<std::uint8_t>(max_depth, root_exponent);
    if (leaf_depth > deepest) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("octree leaf depth {} exceeds {} for root exponent {}",
                                      leaf_depth, deepest, root_exponent));
    }
    const std::int64_t half = pow2(root_exponent - 1U);
    const auto min = try_translate(centre, WorldOffset{.x = -half, .y = -half, .z = -half});
    const auto max = try_translate(centre, WorldOffset{.x = half, .y = half, .z = half});
    if (!min || !max) {
        return make_error(ErrorCode::Overflow,
                          std::format("an octree root of 2^{} units around ({}, {}, {}) leaves the "
                                      "world coordinate range",
                                      root_exponent, centre.x, centre.y, centre.z));
    }
    return OctreeFrame{centre, root_exponent, leaf_depth, WorldBox{.min = *min, .max = *max}};
}

Result<OctreeFrame> OctreeFrame::for_planet(WorldPos centre, const PlanetExtent& extent) {
    if (!positive_finite(extent.radius_m) || !std::isfinite(extent.headroom_m) ||
        extent.headroom_m < 0.0 || !positive_finite(extent.leaf_size_m)) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("planet extent needs radius > 0, headroom >= 0 and leaf "
                                      "size > 0 (got {} m, {} m, {} m)",
                                      extent.radius_m, extent.headroom_m, extent.leaf_size_m));
    }

    const auto reach = metres_to_units(extent.radius_m + extent.headroom_m);
    if (!reach || *reach >= pow2(max_root_exponent - 1U)) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("planet radius + headroom of {} m is too large for one "
                                      "octree",
                                      extent.radius_m + extent.headroom_m));
    }
    // The root's half-edge must exceed the reach so the outermost point is inside the half-open
    // box: 2^(e-1) > reach.
    const auto root_exponent =
        static_cast<std::uint8_t>(1 + std::bit_width(static_cast<std::uint64_t>(*reach)));

    const auto leaf_units = metres_to_units(extent.leaf_size_m);
    if (!leaf_units || *leaf_units < 1 ||
        !std::has_single_bit(static_cast<std::uint64_t>(*leaf_units)) ||
        units_to_metres(*leaf_units) != extent.leaf_size_m) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("leaf size {} m must be a power of two metres no finer than "
                                      "2^-{} m",
                                      extent.leaf_size_m, fraction_bits));
    }
    const auto leaf_exponent =
        static_cast<unsigned>(std::countr_zero(static_cast<std::uint64_t>(*leaf_units)));
    if (leaf_exponent > root_exponent) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("leaf size {} m is larger than the {} m octree root",
                                      extent.leaf_size_m, units_to_metres(pow2(root_exponent))));
    }
    const unsigned leaf_depth = root_exponent - leaf_exponent;
    if (leaf_depth > max_depth) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("a {} m leaf in a {} m root needs depth {}, beyond the "
                                      "maximum of {}; use a larger leaf",
                                      extent.leaf_size_m, units_to_metres(pow2(root_exponent)),
                                      leaf_depth, max_depth));
    }
    return create(centre, root_exponent, static_cast<std::uint8_t>(leaf_depth));
}

std::int64_t OctreeFrame::cell_edge(std::uint8_t depth) const {
    WS_ASSERT(depth <= leaf_depth_, "cell depth beyond the frame's leaf depth");
    return pow2(static_cast<unsigned>(root_exponent_ - depth));
}

WorldBox OctreeFrame::bounds(CellKey key) const {
    WS_ASSERT(accepts(key), "cell key deeper than the frame's leaf depth");
    const CellCoord c = key.coord();
    const std::int64_t edge = cell_edge(c.depth);
    // c < 2^depth and edge = 2^(e - depth), so each product is below 2^e: no overflow.
    const WorldOffset from_min{.x = static_cast<std::int64_t>(c.x) * edge,
                               .y = static_cast<std::int64_t>(c.y) * edge,
                               .z = static_cast<std::int64_t>(c.z) * edge};
    const WorldPos min = root_box_.min + from_min;
    return WorldBox{.min = min, .max = min + WorldOffset{.x = edge, .y = edge, .z = edge}};
}

std::optional<CellKey> OctreeFrame::cell_at(WorldPos p, std::uint8_t depth) const {
    WS_ASSERT(depth <= leaf_depth_, "cell depth beyond the frame's leaf depth");
    if (!root_box_.contains(p)) {
        return std::nullopt;
    }
    // Inside the root box, so each offset is in [0, 2^e) and the subtraction cannot overflow.
    const WorldOffset d = p - root_box_.min;
    const auto shift = static_cast<unsigned>(root_exponent_ - depth);
    return CellKey::from_coord(CellCoord{.depth = depth,
                                         .x = static_cast<std::uint64_t>(d.x) >> shift,
                                         .y = static_cast<std::uint64_t>(d.y) >> shift,
                                         .z = static_cast<std::uint64_t>(d.z) >> shift});
}

std::string OctreeFrame::describe() const {
    const Vec3d c = to_metres(centre_ - WorldPos{});
    return std::format("octree root {} m centred at ({}, {}, {}) m, leaf {} m at depth {}",
                       units_to_metres(pow2(root_exponent_)), c.x, c.y, c.z,
                       units_to_metres(cell_edge(leaf_depth_)), leaf_depth_);
}

} // namespace ws::spatial
