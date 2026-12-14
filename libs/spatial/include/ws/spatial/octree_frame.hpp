#pragma once

#include <ws/core/result.hpp>
#include <ws/spatial/cell_key.hpp>
#include <ws/spatial/units.hpp>

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ws::spatial {

// Axis-aligned box in world units, half-open: min is inside, max is not.
struct WorldBox {
    WorldPos min;
    WorldPos max;

    [[nodiscard]] constexpr bool contains(WorldPos p) const noexcept {
        return p.x >= min.x && p.x < max.x && p.y >= min.y && p.y < max.y && p.z >= min.z &&
               p.z < max.z;
    }

    friend constexpr bool operator==(const WorldBox&, const WorldBox&) noexcept = default;
};

// The cells at one depth that a box overlaps: an inclusive index range on each axis.
struct CellSpan {
    std::uint8_t depth = 0;
    std::uint64_t x0 = 0;
    std::uint64_t x1 = 0;
    std::uint64_t y0 = 0;
    std::uint64_t y1 = 0;
    std::uint64_t z0 = 0;
    std::uint64_t z1 = 0;

    // Cells along the longest axis.
    [[nodiscard]] constexpr std::uint64_t widest() const noexcept {
        return std::max({x1 - x0, y1 - y0, z1 - z0}) + 1;
    }

    // Every cell in the span, in key order; meant for small spans.
    [[nodiscard]] std::vector<CellKey> keys() const;

    friend constexpr bool operator==(const CellSpan&, const CellSpan&) noexcept = default;
};

// How much space a planet's octree must enclose and how finely it divides.
struct PlanetExtent {
    double radius_m = 0.0;
    // Space kept above the surface for terrain relief, structures and anything else built up.
    double headroom_m = 0.0;
    // Edge of the finest cell; must be a power of two metres (..., 0.25, 0.5, 1, 2, ...).
    double leaf_size_m = 0.0;
};

// Places one octree in the world: a cube of edge 2^root_exponent units centred on `centre`, with
// cells down to `leaf_depth`. A cell at depth d has edge 2^(root_exponent - d) units, so every
// cell boundary is an exact integer and point-to-cell lookup is a shift.
//
// Cell keys are meaningful only together with their frame. Root size follows from the planet,
// not a global lattice, so a 12.5 km planet and an Earth-sized one both get their full key depth.
class OctreeFrame {
public:
    // Largest root edge whose half-extent still leaves room in int64 around any valid centre.
    static constexpr std::uint8_t max_root_exponent = 62;

    [[nodiscard]] static Result<OctreeFrame> create(WorldPos centre, std::uint8_t root_exponent,
                                                    std::uint8_t leaf_depth);

    // Smallest root that strictly encloses radius + headroom, divided to the given leaf size.
    [[nodiscard]] static Result<OctreeFrame> for_planet(WorldPos centre,
                                                        const PlanetExtent& extent);

    [[nodiscard]] WorldPos centre() const noexcept { return centre_; }
    [[nodiscard]] std::uint8_t root_exponent() const noexcept { return root_exponent_; }
    [[nodiscard]] std::uint8_t leaf_depth() const noexcept { return leaf_depth_; }
    [[nodiscard]] WorldBox root_box() const noexcept { return root_box_; }

    // Cell edge at `depth`, in units; depth must not exceed leaf_depth().
    [[nodiscard]] std::int64_t cell_edge(std::uint8_t depth) const;

    [[nodiscard]] bool accepts(CellKey key) const noexcept { return key.depth() <= leaf_depth_; }

    // Exact bounds of a cell this frame accepts.
    [[nodiscard]] WorldBox bounds(CellKey key) const;

    // The depth-`depth` cell containing `p`; nullopt outside the root box.
    [[nodiscard]] std::optional<CellKey> cell_at(WorldPos p, std::uint8_t depth) const;

    // The depth-`depth` cells that `box` overlaps, clipped to the root; nullopt when the box is
    // empty or entirely outside.
    [[nodiscard]] std::optional<CellSpan> overlapping(WorldBox box, std::uint8_t depth) const;

    // One line for logs and reports.
    [[nodiscard]] std::string describe() const;

    friend bool operator==(const OctreeFrame&, const OctreeFrame&) noexcept = default;

private:
    OctreeFrame(WorldPos centre, std::uint8_t root_exponent, std::uint8_t leaf_depth,
                WorldBox root_box) noexcept;

    WorldPos centre_;
    std::uint8_t root_exponent_;
    std::uint8_t leaf_depth_;
    WorldBox root_box_;
};

} // namespace ws::spatial
