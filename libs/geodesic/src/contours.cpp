#include <ws/geodesic/contours.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <map>
#include <utility>

namespace ws::geodesic {

using dmath::Vec3;

namespace {

using EdgeKey = std::pair<CellId, CellId>;

EdgeKey key_of(CellId a, CellId b) noexcept {
    return a < b ? EdgeKey{a, b} : EdgeKey{b, a};
}

// Steepness of the field's linear interpolant across a triangle, per unit of chord length,
// which on a fine grid is per radian.
double triangle_slope(const Grid& grid, const Triangle& t, std::span<const double> values) {
    const Vec3& p0 = grid.centre(t.cells[0]);
    const Vec3& p1 = grid.centre(t.cells[1]);
    const Vec3& p2 = grid.centre(t.cells[2]);
    const Vec3 normal = dmath::cross(p1 - p0, p2 - p0);
    const double twice_area = dmath::length(normal);
    if (!(twice_area > 0.0)) {
        return 0.0;
    }
    const Vec3 n = normal * (1.0 / twice_area);
    const double v0 = values[t.cells[0]];
    const Vec3 gradient = ((dmath::cross(n, p0 - p2) * (values[t.cells[1]] - v0)) +
                           (dmath::cross(n, p1 - p0) * (values[t.cells[2]] - v0))) *
                          (1.0 / twice_area);
    return dmath::length(gradient);
}

struct Crossing {
    Vec3 direction;
    double slope = 0.0;
    int triangles = 0;
};

constexpr double same_point = 1e-12;

double angle_between(const Vec3& u, const Vec3& v) {
    return dmath::atan2(dmath::length(dmath::cross(u, v)), dmath::dot(u, v));
}

// Angle from `p` to the arc from a to b.
double arc_distance(const Vec3& p, const Vec3& a, const Vec3& b) {
    const Vec3 n = dmath::cross(a, b);
    const double length = dmath::length(n);
    const auto angle = angle_between;
    if (!(length > 0.0)) {
        return angle(p, a);
    }
    const Vec3 unit = n * (1.0 / length);
    const double height = dmath::dot(p, unit);
    const Vec3 flat = p - (unit * height);
    const bool within = dmath::dot(dmath::cross(a, flat), unit) >= 0.0 &&
                        dmath::dot(dmath::cross(flat, b), unit) >= 0.0;
    if (within && dmath::length(flat) > 0.0) {
        return dmath::atan2(std::abs(height), dmath::length(flat));
    }
    return std::min(angle(p, a), angle(p, b));
}

// Douglas-Peucker over the span from `first` to `last`, with an explicit stack so long contours
// cannot exhaust the call stack.
template <typename PointAt>
void simplify_span(const PointAt& at, std::size_t n, std::size_t first, std::size_t last,
                   double tolerance, std::vector<bool>& keep) {
    std::vector<std::pair<std::size_t, std::size_t>> pending{{first, last}};
    while (!pending.empty()) {
        const auto [from, to] = pending.back();
        pending.pop_back();
        // Indices run past the end and wrap, so a span can cross the loop's start.
        std::size_t worst = from;
        double worst_distance = -1.0;
        for (std::size_t i = from + 1; i < to; ++i) {
            const double d = arc_distance(at(i % n), at(from % n), at(to % n));
            if (d > worst_distance) {
                worst = i;
                worst_distance = d;
            }
        }
        if (worst_distance > tolerance) {
            keep[worst % n] = true;
            pending.emplace_back(worst, to);
            pending.emplace_back(from, worst);
        }
    }
}

struct Segments {
    std::map<EdgeKey, Crossing> crossings;
    // The segment leaving each crossing, keyed by where it starts.
    std::map<EdgeKey, EdgeKey> next;
};

// One segment for each triangle the level passes through, oriented with the higher corners on
// its left.
Segments trace_segments(const Grid& grid, std::span<const double> values, double level) {
    Segments out;
    const auto crossing_on = [&](CellId a, CellId b, double slope) {
        const EdgeKey key = key_of(a, b);
        auto [it, fresh] = out.crossings.try_emplace(key);
        if (fresh) {
            const CellId lo = key.first;
            const CellId hi = key.second;
            const double t = (level - values[lo]) / (values[hi] - values[lo]);
            const Vec3& p = grid.centre(lo);
            it->second.direction = dmath::normalized(p + ((grid.centre(hi) - p) * t));
        }
        it->second.slope += slope;
        ++it->second.triangles;
        return key;
    };
    for (TriangleId id = 0; id < grid.triangle_count(); ++id) {
        const Triangle& t = grid.triangle(id);
        std::array<bool, 3> above{};
        int count = 0;
        for (std::size_t k = 0; k < 3; ++k) {
            above.at(k) = values[t.cells.at(k)] >= level;
            count += above.at(k) ? 1 : 0;
        }
        if (count == 0 || count == 3) {
            continue;
        }
        // The corner alone on its side; with corners counter-clockwise, the line runs from the
        // edge leaving it to the edge arriving at it when it is above, and back when it is below.
        const bool lone_above = count == 1;
        std::size_t lone = 0;
        while (above.at(lone) != lone_above) {
            ++lone;
        }
        const CellId at = t.cells.at(lone);
        const double slope = triangle_slope(grid, t, values);
        const EdgeKey leaving = crossing_on(at, t.cells.at((lone + 1) % 3), slope);
        const EdgeKey arriving = crossing_on(t.cells.at((lone + 2) % 3), at, slope);
        if (lone_above) {
            out.next.emplace(leaving, arriving);
        } else {
            out.next.emplace(arriving, leaving);
        }
    }
    return out;
}

// A cell exactly at the level puts the crossings on all its edges at its centre.
Contour merge_repeats(const Contour& line) {
    Contour distinct;
    for (const ContourPoint& p : line) {
        if (distinct.empty() ||
            angle_between(distinct.back().direction, p.direction) > same_point) {
            distinct.push_back(p);
        }
    }
    while (distinct.size() > 1 &&
           angle_between(distinct.back().direction, distinct.front().direction) <= same_point) {
        distinct.pop_back();
    }
    return distinct;
}

} // namespace

std::vector<Contour> contours(const Grid& grid, std::span<const double> values, double level) {
    WS_ASSERT(values.size() == grid.cell_count(), "one value per cell");
    const Segments segments = trace_segments(grid, values, level);
    std::vector<Contour> out;
    std::map<EdgeKey, bool> visited;
    for (const auto& [start, unused] : segments.next) {
        if (visited[start]) {
            continue;
        }
        Contour line;
        EdgeKey at = start;
        while (!visited[at]) {
            visited[at] = true;
            const Crossing& c = segments.crossings.at(at);
            line.push_back({.direction = c.direction, .slope = c.slope / c.triangles});
            at = segments.next.at(at);
        }
        WS_ASSERT(at == start, "contours on a closed surface close");
        Contour distinct = merge_repeats(line);
        if (distinct.size() >= 3) {
            out.push_back(std::move(distinct));
        }
    }
    return out;
}

Contour smoothed(const Contour& contour, double sigma) {
    const std::size_t n = contour.size();
    if (n <= 3 || !(sigma > 0.0)) {
        return contour;
    }
    const auto angle = [](const Vec3& a, const Vec3& b) {
        return dmath::atan2(dmath::length(dmath::cross(a, b)), dmath::dot(a, b));
    };
    // Distance along the line from the first point to each, and around it whole.
    std::vector<double> along(n + 1, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
        along[i + 1] = along[i] + angle(contour[i].direction, contour[(i + 1) % n].direction);
    }
    const double around = along[n];
    const double reach = std::min(3.0 * sigma, 0.5 * around);
    const double spread = 2.0 * sigma * sigma;
    Contour out;
    out.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        Vec3 sum = contour[i].direction;
        double slope = contour[i].slope;
        double weights = 1.0;
        const auto add = [&](std::size_t j, double d) {
            const double w = dmath::exp(-(d * d) / spread);
            sum = sum + (contour[j].direction * w);
            slope += contour[j].slope * w;
            weights += w;
        };
        // Ahead of the point up to the reach, then behind it, never meeting the points ahead.
        std::size_t ahead = 1;
        for (; ahead < n; ++ahead) {
            const std::size_t j = (i + ahead) % n;
            const double d = j > i ? along[j] - along[i] : around - along[i] + along[j];
            if (d > reach) {
                break;
            }
            add(j, d);
        }
        for (std::size_t behind = 1; behind + ahead < n + 1; ++behind) {
            const std::size_t j = (i + n - behind) % n;
            const double d = j < i ? along[i] - along[j] : around - along[j] + along[i];
            if (d >= reach) {
                break;
            }
            add(j, d);
        }
        out.push_back({.direction = dmath::normalized(sum), .slope = slope / weights});
    }
    return out;
}

std::vector<Vec3> smoothed_path(std::span<const Vec3> points, double sigma) {
    const std::size_t n = points.size();
    std::vector<Vec3> out(points.begin(), points.end());
    if (n <= 2 || !(sigma > 0.0)) {
        return out;
    }
    std::vector<double> along(n, 0.0);
    for (std::size_t i = 1; i < n; ++i) {
        along[i] =
            along[i - 1] + dmath::atan2(dmath::length(dmath::cross(points[i - 1], points[i])),
                                        dmath::dot(points[i - 1], points[i]));
    }
    for (std::size_t i = 1; i + 1 < n; ++i) {
        const double s = std::min(sigma, std::min(along[i], along[n - 1] - along[i]) / 3.0);
        if (!(s > 0.0)) {
            continue;
        }
        // Three of the narrowed sigma never reach past either end.
        const double reach = 3.0 * s;
        const double spread = 2.0 * s * s;
        Vec3 sum = points[i];
        for (std::size_t j = i + 1; j < n && along[j] - along[i] <= reach; ++j) {
            const double d = along[j] - along[i];
            sum = sum + (points[j] * dmath::exp(-(d * d) / spread));
        }
        for (std::size_t back = 1; back <= i && along[i] - along[i - back] <= reach; ++back) {
            const double d = along[i] - along[i - back];
            sum = sum + (points[i - back] * dmath::exp(-(d * d) / spread));
        }
        out[i] = dmath::normalized(sum);
    }
    return out;
}

std::vector<std::size_t> simplify(const Contour& contour, double tolerance) {
    const std::size_t n = contour.size();
    std::vector<std::size_t> kept;
    if (n <= 3) {
        for (std::size_t i = 0; i < n; ++i) {
            kept.push_back(i);
        }
        return kept;
    }
    // Split the loop at its first point and the point farthest from it.
    std::size_t far = 1;
    double far_angle = -1.0;
    for (std::size_t i = 1; i < n; ++i) {
        const Vec3& a = contour[0].direction;
        const Vec3& b = contour[i].direction;
        const double angle = dmath::atan2(dmath::length(dmath::cross(a, b)), dmath::dot(a, b));
        if (angle > far_angle) {
            far = i;
            far_angle = angle;
        }
    }
    std::vector<bool> keep(n, false);
    keep[0] = true;
    keep[far] = true;
    const auto at = [&](std::size_t i) -> const Vec3& { return contour[i].direction; };
    simplify_span(at, n, 0, far, tolerance, keep);
    simplify_span(at, n, far, n, tolerance, keep);
    for (std::size_t i = 0; i < n; ++i) {
        if (keep[i]) {
            kept.push_back(i);
        }
    }
    // A loop needs three points to enclose anything: add the one farthest from the two kept.
    if (kept.size() < 3) {
        std::size_t widest = 1;
        double widest_distance = -1.0;
        for (std::size_t i = 1; i < n; ++i) {
            const double d =
                arc_distance(contour[i].direction, contour[0].direction, contour[far].direction);
            if (i != far && d > widest_distance) {
                widest = i;
                widest_distance = d;
            }
        }
        kept.push_back(widest);
        std::ranges::sort(kept);
    }
    return kept;
}

std::vector<std::size_t> simplify_path(std::span<const Vec3> points, double tolerance) {
    const std::size_t n = points.size();
    std::vector<std::size_t> kept;
    if (n <= 2) {
        for (std::size_t i = 0; i < n; ++i) {
            kept.push_back(i);
        }
        return kept;
    }
    std::vector<bool> keep(n, false);
    keep[0] = true;
    keep[n - 1] = true;
    simplify_span([&](std::size_t i) -> const Vec3& { return points[i]; }, n, 0, n - 1, tolerance,
                  keep);
    for (std::size_t i = 0; i < n; ++i) {
        if (keep[i]) {
            kept.push_back(i);
        }
    }
    return kept;
}

} // namespace ws::geodesic
