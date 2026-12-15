#pragma once

#include <ws/dmath/vec3.hpp>
#include <ws/geodesic/grid.hpp>

#include <cstddef>
#include <span>
#include <vector>

namespace ws::geodesic {

struct ContourPoint {
    dmath::Vec3 direction;
    // How steeply the field rises across the contour there, in field units per radian.
    double slope = 0.0;
};

// A closed contour line, higher values on its left: counter-clockwise around ground above the
// level, seen from outside the sphere.
using Contour = std::vector<ContourPoint>;

// Where the field, held at the cells and linear across each triangle, crosses `level`; a cell
// exactly at the level counts as above it. Each contour point lies on a triangle edge, so the
// lines follow the field between cells rather than the cells' outlines. `values` has one entry
// per cell. Points closer together than rounding can tell apart are merged, and lines left
// with fewer than three points are dropped. Deterministic: the same grid, values and level give the
// same contours in the same order.
[[nodiscard]] std::vector<Contour> contours(const Grid& grid, std::span<const double> values,
                                            double level);

// The contour smoothed along its length: each point moved to the Gaussian-weighted mean of the
// points within three `sigma` radians of it along the line, its slope likewise. Wiggles much
// shorter than `sigma`, such as the zigzag a line takes between a grid's cells, are smoothed
// away; bends much longer keep their shape. Same points in the same order; three or fewer, or a
// `sigma` that is not positive, are returned unchanged.
[[nodiscard]] Contour smoothed(const Contour& contour, double sigma);

// An open path smoothed the same way, its ends kept where they are: each point is smoothed over
// no more than a third of its distance along the path to the nearer end, so the path still meets
// its ends, and whatever else meets it there. Two points or fewer, or a `sigma` that is not
// positive, are returned unchanged.
[[nodiscard]] std::vector<dmath::Vec3> smoothed_path(std::span<const dmath::Vec3> points,
                                                     double sigma);

// The points of a closed contour to keep so none left out is farther than `tolerance` radians
// from the arc between the kept points either side of it (Douglas-Peucker on the sphere), in
// order. Contours of three points or fewer are kept whole.
[[nodiscard]] std::vector<std::size_t> simplify(const Contour& contour, double tolerance);

// The points of an open path to keep, its two ends among them, so none left out is farther than
// `tolerance` radians from the arc between the kept points either side of it.
[[nodiscard]] std::vector<std::size_t> simplify_path(std::span<const dmath::Vec3> points,
                                                     double tolerance);

} // namespace ws::geodesic
