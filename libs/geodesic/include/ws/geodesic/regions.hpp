#pragma once

#include <ws/dmath/vec3.hpp>
#include <ws/geodesic/grid.hpp>

#include <cstdint>
#include <span>
#include <vector>

namespace ws::geodesic {

using RegionId = std::uint32_t;

// The sphere split into regions by a label held at each cell: every region is a connected set of
// cells sharing one label, and its outline runs between cells rather than around them. Where two
// regions meet, the border crosses each grid edge between them where the cells' margins (how
// firmly each holds its label) balance; where three meet within a triangle, their borders join at
// one point inside it. Neighbouring regions share their borders exactly, as chains running from
// one such junction to the next, so outlines built from the same chains tile the sphere with no
// gaps or overlaps.
struct Regions {
    struct Region {
        std::uint32_t label = 0;
        std::uint32_t cells = 0;
        // The closed outlines bounding the region, each with the region on its left.
        std::vector<std::uint32_t> outlines;
    };

    // A border between two regions, from junction to junction, or closed when it meets none:
    // then its last point joins its first. `left` lies on its left walking from first to last.
    struct Chain {
        std::vector<dmath::Vec3> points;
        RegionId left = 0;
        RegionId right = 0;
        bool closed = false;
    };

    struct Part {
        std::uint32_t chain = 0;
        // Walked from last point to first, when the region lies on the chain's right.
        bool reversed = false;
    };

    // A closed outline, counter-clockwise around its region seen from outside the sphere, as
    // chains walked end to start in turn; each part's last point is the next part's first.
    struct Outline {
        RegionId region = 0;
        std::vector<Part> parts;
    };

    std::vector<RegionId> region_of_cell;
    std::vector<Region> regions;
    std::vector<Chain> chains;
    std::vector<Outline> outlines;
};

// Regions of the labelled grid, numbered in order of their lowest cell. `labels` and `margins`
// hold one entry per cell; margins are positive. A border crosses each grid edge at least 1/16 of
// its length from either cell, so no two border points coincide. Deterministic: the same grid,
// labels and margins give the same regions, chains and outlines in the same order.
[[nodiscard]] Regions regions(const Grid& grid, std::span<const std::uint32_t> labels,
                              std::span<const double> margins);

// The points of an outline in order, without repeating the joins between its chains.
[[nodiscard]] std::vector<dmath::Vec3> outline_points(const Regions& regions,
                                                      const Regions::Outline& outline);

} // namespace ws::geodesic
