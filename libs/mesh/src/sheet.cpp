#include <ws/mesh/sheet.hpp>

#include <ws/dmath/math.hpp>

#include <manifold/polygon.h>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <format>
#include <limits>
#include <optional>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

namespace ws::mesh {

using dmath::Vec3;

dmath::Vec3 BoxBounds::corner(unsigned k) const noexcept {
    return {.x = (k & 1U) != 0 ? max.x : min.x,
            .y = (k & 2U) != 0 ? max.y : min.y,
            .z = (k & 4U) != 0 ? max.z : min.z};
}

namespace {

double coord(const Vec3& p, int axis) noexcept {
    switch (axis) {
    case 0:
        return p.x;
    case 1:
        return p.y;
    default:
        return p.z;
    }
}

void set_coord(Vec3& p, int axis, double value) noexcept {
    switch (axis) {
    case 0:
        p.x = value;
        break;
    case 1:
        p.y = value;
        break;
    default:
        p.z = value;
        break;
    }
}

bool position_less(const Vec3& a, const Vec3& b) noexcept {
    return std::tie(a.x, a.y, a.z) < std::tie(b.x, b.y, b.z);
}

using PositionKey = std::array<std::uint64_t, 3>;

PositionKey key_of(const Vec3& p) noexcept {
    return {std::bit_cast<std::uint64_t>(p.x), std::bit_cast<std::uint64_t>(p.y),
            std::bit_cast<std::uint64_t>(p.z)};
}

// The box's sides: side s lies on axis s / 2, at the box's max when s is odd.
constexpr int sides = 6;

int axis_of(int side) noexcept {
    return side / 2;
}

bool is_max(int side) noexcept {
    return side % 2 == 1;
}

double value_of(const BoxBounds& box, int side) noexcept {
    return coord(is_max(side) ? box.max : box.min, axis_of(side));
}

// Positive inside the box, zero on the side.
double inward(const BoxBounds& box, int side, const Vec3& p) noexcept {
    const double d = coord(p, axis_of(side)) - value_of(box, side);
    return is_max(side) ? -d : d;
}

// A point of a triangle cut by the box's sides, and what it was made from: a corner of the
// triangle, a point where an edge of it crosses a side, or where sides meet inside it.
struct CutPoint {
    Vec3 at;
    int corner = -1;
    // The triangle's edge it lies on, as its corners, lower first.
    int from = -1;
    int to = -1;
    // Sides it lies on, ascending.
    std::array<int, 3> on{};
    int on_count = 0;

    [[nodiscard]] bool lies_on(int side) const noexcept {
        return std::ranges::contains(std::span(on).first(static_cast<std::size_t>(on_count)), side);
    }
    void add_side(int side) noexcept {
        if (lies_on(side) || std::cmp_equal(on_count, on.size())) {
            return;
        }
        on.at(static_cast<std::size_t>(on_count)) = side;
        ++on_count;
        std::ranges::sort(std::span(on).first(static_cast<std::size_t>(on_count)));
    }
};

// Edges of the triangle a point lies on, as corner pairs, lower first.
std::array<std::pair<int, int>, 2> edges_through(const CutPoint& p) noexcept {
    constexpr std::pair<int, int> none{-1, -1};
    if (p.corner >= 0) {
        const int next = (p.corner + 1) % 3;
        const int prev = (p.corner + 2) % 3;
        return {std::pair{std::min(p.corner, next), std::max(p.corner, next)},
                std::pair{std::min(p.corner, prev), std::max(p.corner, prev)}};
    }
    if (p.from >= 0) {
        return {std::pair{p.from, p.to}, none};
    }
    return {none, none};
}

std::optional<std::pair<int, int>> shared_edge(const CutPoint& a, const CutPoint& b) noexcept {
    for (const auto& ea : edges_through(a)) {
        if (ea.first < 0) {
            continue;
        }
        for (const auto& eb : edges_through(b)) {
            if (ea == eb) {
                return ea;
            }
        }
    }
    return std::nullopt;
}

class TriangleCut {
public:
    TriangleCut(const std::array<Vec3, 3>& corners, const BoxBounds& box)
        : corners_(corners), sorted_(sorted(corners)),
          normal_(dmath::cross(sorted_[1] - sorted_[0], sorted_[2] - sorted_[0])), box_(box) {}

    // The triangle's polygon inside the box; empty when nothing of it with any area is.
    [[nodiscard]] Result<std::vector<CutPoint>> polygon() const {
        std::vector<CutPoint> poly;
        poly.reserve(9);
        for (int k = 0; k < 3; ++k) {
            poly.push_back({.at = corners_.at(static_cast<std::size_t>(k)), .corner = k});
        }
        for (int side = 0; side < sides && !poly.empty(); ++side) {
            auto next = clip(poly, side);
            if (!next) {
                return std::unexpected{std::move(next.error())};
            }
            poly = std::move(*next);
        }
        return poly;
    }

private:
    static std::array<Vec3, 3> sorted(std::array<Vec3, 3> c) {
        std::ranges::sort(c, position_less);
        return c;
    }

    Result<std::vector<CutPoint>> clip(std::vector<CutPoint>& poly, int side) const {
        std::vector<double> d;
        d.reserve(poly.size());
        for (CutPoint& p : poly) {
            d.push_back(inward(box_, side, p.at));
            if (d.back() == 0.0) {
                p.add_side(side);
            }
        }
        std::vector<CutPoint> out;
        out.reserve(poly.size() + 2);
        for (std::size_t i = 0; i < poly.size(); ++i) {
            const std::size_t j = (i + 1) % poly.size();
            if (d[i] >= 0.0) {
                out.push_back(poly[i]);
            }
            if ((d[i] > 0.0 && d[j] < 0.0) || (d[i] < 0.0 && d[j] > 0.0)) {
                auto c = crossing(poly[i], poly[j], side);
                if (!c) {
                    return std::unexpected{std::move(c.error())};
                }
                out.push_back(*c);
            }
        }
        return out;
    }

    // Where the polygon's edge from a to b crosses the side. Polygon edges run along the
    // triangle's edges or along sides already cut by, and the point is worked out from those
    // alone, so a box on either side of any of them makes exactly the same point.
    [[nodiscard]] Result<CutPoint> crossing(const CutPoint& a, const CutPoint& b, int side) const {
        const int axis = axis_of(side);
        const double value = value_of(box_, side);
        if (const auto edge = shared_edge(a, b)) {
            Vec3 p = corners_.at(static_cast<std::size_t>(edge->first));
            Vec3 q = corners_.at(static_cast<std::size_t>(edge->second));
            if (position_less(q, p)) {
                std::swap(p, q);
            }
            const double t = (value - coord(p, axis)) / (coord(q, axis) - coord(p, axis));
            Vec3 at = p + ((q - p) * t);
            set_coord(at, axis, value);
            CutPoint out{.at = at, .corner = -1, .from = edge->first, .to = edge->second};
            out.add_side(side);
            return out;
        }
        CutPoint out;
        for (int k = 0; k < a.on_count; ++k) {
            const int s = a.on.at(static_cast<std::size_t>(k));
            if (b.lies_on(s)) {
                out.add_side(s);
            }
        }
        if (out.on_count == 0) {
            return make_error(ErrorCode::Unknown,
                              "a cut polygon's edge runs along neither the triangle nor a side");
        }
        out.add_side(side);
        if (out.on_count == 3) {
            // Three sides meet only at a corner of the box.
            for (int k = 0; k < 3; ++k) {
                const int s = out.on.at(static_cast<std::size_t>(k));
                set_coord(out.at, axis_of(s), value_of(box_, s));
            }
            return out;
        }
        // Where the line two sides share passes through the triangle's plane.
        const int s0 = out.on[0];
        const int s1 = out.on[1];
        const int u = axis_of(s0);
        const int v = axis_of(s1);
        if (u == v) {
            return make_error(ErrorCode::Unknown,
                              "a cut polygon's edge lies in two parallel sides");
        }
        const int w = 3 - u - v;
        const double vu = value_of(box_, s0);
        const double vv = value_of(box_, s1);
        const Vec3& o = sorted_[0];
        const double rise =
            ((coord(normal_, u) * (vu - coord(o, u))) + (coord(normal_, v) * (vv - coord(o, v)))) /
            coord(normal_, w);
        set_coord(out.at, u, vu);
        set_coord(out.at, v, vv);
        set_coord(out.at, w, coord(o, w) - rise);
        return out;
    }

    std::array<Vec3, 3> corners_;
    std::array<Vec3, 3> sorted_;
    Vec3 normal_;
    const BoxBounds& box_;
};

// Whether a triangle lying wholly in one of the box's sides belongs to another box: the one it
// faces into.
bool faces_away(const std::array<Vec3, 3>& c, const BoxBounds& box) noexcept {
    const Vec3 n = dmath::cross(c[1] - c[0], c[2] - c[0]);
    for (int side = 0; side < sides; ++side) {
        const int axis = axis_of(side);
        const double value = value_of(box, side);
        if (coord(c[0], axis) == value && coord(c[1], axis) == value &&
            coord(c[2], axis) == value) {
            const double out = is_max(side) ? coord(n, axis) : -coord(n, axis);
            return !(out > 0.0);
        }
    }
    return false;
}

bool wholly_inside(const std::array<Vec3, 3>& c, const BoxBounds& box) noexcept {
    for (int side = 0; side < sides; ++side) {
        for (const Vec3& p : c) {
            if (!(inward(box, side, p) > 0.0)) {
                return false;
            }
        }
    }
    return true;
}

bool wholly_outside(const std::array<Vec3, 3>& c, const BoxBounds& box) noexcept {
    for (int side = 0; side < sides; ++side) {
        if (std::ranges::all_of(c, [&](const Vec3& p) { return inward(box, side, p) < 0.0; })) {
            return true;
        }
    }
    return false;
}

// Triangles given corner by corner, joined where positions are equal.
TriangleMesh joined(const std::vector<Vec3>& corners, const std::vector<MaterialId>& materials) {
    std::vector<std::pair<PositionKey, std::uint32_t>> order;
    order.reserve(corners.size());
    for (std::size_t k = 0; k < corners.size(); ++k) {
        order.emplace_back(key_of(corners[k]), static_cast<std::uint32_t>(k));
    }
    std::ranges::sort(order);
    TriangleMesh out;
    std::vector<std::uint32_t> vertex(corners.size(), 0);
    for (std::size_t k = 0; k < order.size(); ++k) {
        if (k == 0 || order[k].first != order[k - 1].first) {
            out.positions.push_back(corners[order[k].second]);
        }
        vertex[order[k].second] = static_cast<std::uint32_t>(out.positions.size() - 1);
    }
    out.triangles.reserve(materials.size());
    for (std::size_t t = 0; t < materials.size(); ++t) {
        out.triangles.push_back(
            {.corners = {vertex[3 * t], vertex[(3 * t) + 1], vertex[(3 * t) + 2]},
             .material = materials[t]});
    }
    return out;
}

} // namespace

TriangleMesh clip_to_box(const TriangleMesh& surface, const BoxBounds& box) {
    std::vector<Vec3> corners;
    std::vector<MaterialId> materials;
    const auto emit = [&](const Vec3& a, const Vec3& b, const Vec3& c, MaterialId m) {
        corners.insert(corners.end(), {a, b, c});
        materials.push_back(m);
    };
    for (const Triangle& t : surface.triangles) {
        const std::array<Vec3, 3> c{surface.positions.at(t.corners[0]),
                                    surface.positions.at(t.corners[1]),
                                    surface.positions.at(t.corners[2])};
        if (wholly_outside(c, box) || faces_away(c, box)) {
            continue;
        }
        if (wholly_inside(c, box)) {
            emit(c[0], c[1], c[2], t.material);
            continue;
        }
        auto poly = TriangleCut(c, box).polygon();
        // Cuts fail only on polygons no sound mesh makes; such a triangle keeps nothing.
        if (!poly) {
            continue;
        }
        std::vector<Vec3> ring;
        for (const CutPoint& p : *poly) {
            if (ring.empty() || ring.back() != p.at) {
                ring.push_back(p.at);
            }
        }
        while (ring.size() > 1 && ring.back() == ring.front()) {
            ring.pop_back();
        }
        // The polygon is convex, so a fan covers it.
        for (std::size_t k = 1; k + 1 < ring.size(); ++k) {
            emit(ring[0], ring[k], ring[k + 1], t.material);
        }
    }
    return joined(corners, materials);
}

namespace {

using Edge = std::pair<std::uint32_t, std::uint32_t>;

// One side of the box, seen from outside: u and v run across it so that u, v and the outward
// normal turn counter-clockwise, and its outline is walked counter-clockwise from corner 0.
struct SideFrame {
    int side = 0;
    int axis = 0;
    int u = 0;
    int v = 0;
    double u0 = 0.0;
    double u1 = 0.0;
    double v0 = 0.0;
    double v1 = 0.0;

    SideFrame(const BoxBounds& box, int s)
        : side(s), axis(axis_of(s)), u((axis + (is_max(s) ? 1 : 2)) % 3),
          v((axis + (is_max(s) ? 2 : 1)) % 3), u0(coord(box.min, u)), u1(coord(box.max, u)),
          v0(coord(box.min, v)), v1(coord(box.max, v)) {}

    // Position along the outline, walked counter-clockwise: the edge it lies on, then how far
    // along. Corners start their edge. Empty off the outline.
    [[nodiscard]] std::optional<std::pair<int, double>> along(const Vec3& p) const noexcept {
        const double pu = coord(p, u);
        const double pv = coord(p, v);
        if (pv == v0 && pu != u1) {
            return std::pair{0, pu};
        }
        if (pu == u1 && pv != v1) {
            return std::pair{1, pv};
        }
        if (pv == v1 && pu != u0) {
            return std::pair{2, -pu};
        }
        if (pu == u0 && pv != v0) {
            return std::pair{3, -pv};
        }
        return std::nullopt;
    }

    // The outline's corners counter-clockwise, as positions.
    [[nodiscard]] std::array<Vec3, 4> corners(const BoxBounds& box) const noexcept {
        std::array<Vec3, 4> out{};
        const std::array<std::pair<double, double>, 4> at{{{u0, v0}, {u1, v0}, {u1, v1}, {u0, v1}}};
        for (std::size_t k = 0; k < out.size(); ++k) {
            Vec3 p;
            set_coord(p, axis, value_of(box, side));
            set_coord(p, u, at.at(k).first);
            set_coord(p, v, at.at(k).second);
            out.at(k) = p;
        }
        return out;
    }

    [[nodiscard]] manifold::vec2 flat(const Vec3& p) const noexcept {
        return {coord(p, u), coord(p, v)};
    }
};

unsigned corner_index(const BoxBounds& box, const Vec3& p) noexcept {
    return (p.x == box.max.x ? 1U : 0U) | (p.y == box.max.y ? 2U : 0U) |
           (p.z == box.max.z ? 4U : 0U);
}

// Edges of the sheet no triangle runs back along, each as its triangle winds it.
Result<std::vector<Edge>> open_edges(const TriangleMesh& sheet) {
    std::vector<Edge> edges;
    edges.reserve(3 * sheet.triangles.size());
    for (const Triangle& t : sheet.triangles) {
        for (std::size_t k = 0; k < 3; ++k) {
            edges.emplace_back(t.corners.at(k), t.corners.at((k + 1) % 3));
        }
    }
    std::ranges::sort(edges);
    if (std::ranges::adjacent_find(edges) != edges.end()) {
        return make_error(ErrorCode::InvalidArgument,
                          "a sheet runs along one edge twice the same way");
    }
    std::vector<Edge> out;
    for (const Edge& e : edges) {
        if (!std::ranges::binary_search(edges, Edge{e.second, e.first})) {
            out.push_back(e);
        }
    }
    return out;
}

// Builds the faces filling the box's sides inside the volume.
class Closer {
public:
    Closer(TriangleMesh sheet, const BoxBounds& box, CornerMask inside, MaterialId closing)
        : box_(box), inside_(inside), closing_(closing), out_(std::move(sheet)) {}

    Result<TriangleMesh> run() {
        auto open = open_edges(out_);
        if (!open) {
            return std::unexpected{std::move(open.error())};
        }
        std::array<std::vector<Edge>, sides> on_side;
        for (const Edge& e : *open) {
            const Vec3& a = out_.positions.at(e.first);
            const Vec3& b = out_.positions.at(e.second);
            int found = -1;
            for (int s = 0; s < sides; ++s) {
                const int axis = axis_of(s);
                const double value = value_of(box_, s);
                if (coord(a, axis) == value && coord(b, axis) == value) {
                    if (found >= 0) {
                        return make_error(ErrorCode::InvalidArgument,
                                          "a sheet's open edge runs along an edge of its box");
                    }
                    found = s;
                }
            }
            if (found < 0) {
                return make_error(ErrorCode::InvalidArgument,
                                  "a sheet is open inside its box, so bounds no volume");
            }
            // The side's fill runs back along the sheet's edge.
            on_side.at(static_cast<std::size_t>(found)).emplace_back(e.second, e.first);
        }
        for (int s = 0; s < sides; ++s) {
            if (auto filled = fill(SideFrame(box_, s), on_side.at(static_cast<std::size_t>(s)));
                !filled) {
                return std::unexpected{std::move(filled.error())};
            }
        }
        if (!out_.triangles.empty() && !is_closed(out_)) {
            return make_error(ErrorCode::Unknown, "a sheet closed in its box is still open");
        }
        return std::move(out_);
    }

private:
    struct Stop {
        std::pair<int, double> along;
        std::uint32_t vertex = 0;
        bool starts = false;
    };

    // A side's open edges, each running from one vertex to the next.
    struct Runs {
        std::vector<Edge> next;
        std::vector<std::uint32_t> ends;

        [[nodiscard]] std::optional<std::uint32_t> follow(std::uint32_t v) const {
            const auto it = std::ranges::lower_bound(next, Edge{v, 0});
            if (it == next.end() || it->first != v) {
                return std::nullopt;
            }
            return it->second;
        }
        [[nodiscard]] bool ends_at(std::uint32_t v) const {
            return std::ranges::binary_search(ends, v);
        }
    };

    using Loops = std::vector<std::vector<std::uint32_t>>;

    Status fill(const SideFrame& f, const std::vector<Edge>& edges) {
        auto runs = runs_of(edges);
        if (!runs) {
            return std::unexpected{std::move(runs.error())};
        }
        auto stops = stops_of(f, *runs);
        if (!stops) {
            return std::unexpected{std::move(stops.error())};
        }
        Loops loops;
        std::array<bool, 4> corner_used{};
        std::vector<bool> visited(out_.positions.size(), false);
        if (auto walked = walk(f, *runs, *stops, loops, corner_used, visited); !walked) {
            return walked;
        }
        if (auto closed = loops_within(*runs, visited, loops); !closed) {
            return closed;
        }
        if (auto agreed = corners_agree(f, *stops, corner_used, loops); !agreed) {
            return agreed;
        }
        return triangulate(f, loops);
    }

    static Result<Runs> runs_of(const std::vector<Edge>& edges) {
        Runs runs{.next = edges, .ends = {}};
        std::ranges::sort(runs.next);
        runs.ends.reserve(edges.size());
        for (const Edge& e : runs.next) {
            runs.ends.push_back(e.second);
        }
        std::ranges::sort(runs.ends);
        const bool forks =
            std::ranges::adjacent_find(runs.next, {}, &Edge::first) != runs.next.end();
        if (forks || std::ranges::adjacent_find(runs.ends) != runs.ends.end()) {
            return make_error(ErrorCode::Unsupported,
                              "a sheet touches a side of its box at a single point");
        }
        return runs;
    }

    // Where runs across the side start and end, on its outline, in order around it; nothing else
    // of them may touch the outline.
    [[nodiscard]] Result<std::vector<Stop>> stops_of(const SideFrame& f, const Runs& runs) const {
        std::vector<Stop> stops;
        for (const Edge& e : runs.next) {
            const bool starts = !runs.ends_at(e.first);
            const auto first = f.along(out_.positions.at(e.first));
            if (starts != first.has_value()) {
                return starts
                           ? make_error(ErrorCode::InvalidArgument,
                                        "a sheet's open edge stops inside a side of its box")
                           : make_error(ErrorCode::Unsupported,
                                        "a sheet's open edge runs through the outline of a side");
            }
            if (starts) {
                stops.push_back({.along = *first, .vertex = e.first, .starts = true});
            }
            if (!runs.follow(e.second)) {
                const auto last = f.along(out_.positions.at(e.second));
                if (!last) {
                    return make_error(ErrorCode::InvalidArgument,
                                      "a sheet's open edge stops inside a side of its box");
                }
                stops.push_back({.along = *last, .vertex = e.second, .starts = false});
            }
        }
        std::ranges::sort(stops, {}, &Stop::along);
        if (std::ranges::adjacent_find(stops, {}, &Stop::along) != stops.end()) {
            return make_error(ErrorCode::Unsupported,
                              "a sheet crosses an edge of its box twice at one point");
        }
        if (std::ranges::any_of(stops, [&](const Stop& s) {
                return s.along.second == corner_along(f, s.along.first);
            })) {
            return make_error(ErrorCode::Unsupported,
                              "a sheet passes exactly through a corner of its box");
        }
        return stops;
    }

    // Loops of runs joined by the stretches of outline lying inside, from each run's end on to
    // the next run's start.
    Status walk(const SideFrame& f, const Runs& runs, const std::vector<Stop>& stops, Loops& loops,
                std::array<bool, 4>& corner_used, std::vector<bool>& visited) {
        const std::array<Vec3, 4> corners = f.corners(box_);
        std::vector<bool> used(stops.size(), false);
        for (std::size_t first = 0; first < stops.size(); ++first) {
            if (!stops[first].starts || used[first]) {
                continue;
            }
            std::vector<std::uint32_t> loop;
            std::size_t at = first;
            do {
                used[at] = true;
                std::uint32_t v = stops[at].vertex;
                loop.push_back(v);
                visited[v] = true;
                while (const auto n = runs.follow(v)) {
                    if (visited[*n]) {
                        return make_error(ErrorCode::Unknown, "a run across a side never ends");
                    }
                    v = *n;
                    loop.push_back(v);
                    visited[v] = true;
                }
                const auto end = std::ranges::find_if(
                    stops, [&](const Stop& s) { return s.vertex == v && !s.starts; });
                if (end == stops.end()) {
                    return make_error(ErrorCode::Unknown, "a run across a side has no end");
                }
                const auto from = static_cast<std::size_t>(end - stops.begin());
                const std::size_t to = (from + 1) % stops.size();
                if (!stops[to].starts) {
                    return make_error(ErrorCode::InvalidArgument,
                                      "a sheet's runs across a side of its box disagree on which "
                                      "way the inside lies");
                }
                for (const int c : corners_between(f, stops[from].along, stops[to].along)) {
                    corner_used.at(static_cast<std::size_t>(c)) = true;
                    loop.push_back(corner_vertex(corners.at(static_cast<std::size_t>(c))));
                }
                at = to;
            } while (at != first);
            loops.push_back(std::move(loop));
        }
        return {};
    }

    // Loops lying wholly within the side, never reaching its outline.
    static Status loops_within(const Runs& runs, std::vector<bool>& visited, Loops& loops) {
        for (const Edge& e : runs.next) {
            if (visited[e.first]) {
                continue;
            }
            std::vector<std::uint32_t> loop;
            std::uint32_t v = e.first;
            while (!visited[v]) {
                visited[v] = true;
                loop.push_back(v);
                const auto n = runs.follow(v);
                if (!n) {
                    return make_error(ErrorCode::Unknown, "a loop across a side is open");
                }
                v = *n;
            }
            loops.push_back(std::move(loop));
        }
        return {};
    }

    // The corners filled must be those inside; a side no run crosses is filled whole or not at all.
    Status corners_agree(const SideFrame& f, const std::vector<Stop>& stops,
                         const std::array<bool, 4>& corner_used, Loops& loops) {
        const std::array<Vec3, 4> corners = f.corners(box_);
        const auto disagree = [] {
            return make_error(ErrorCode::InvalidArgument,
                              "a box's corners disagree with its sheet");
        };
        if (!stops.empty()) {
            for (std::size_t k = 0; k < corners.size(); ++k) {
                if (corner_used.at(k) != is_inside(corners.at(k))) {
                    return disagree();
                }
            }
            return {};
        }
        const bool whole = is_inside(corners[0]);
        if (std::ranges::any_of(corners, [&](const Vec3& c) { return is_inside(c) != whole; })) {
            return disagree();
        }
        if (whole) {
            std::vector<std::uint32_t> loop;
            loop.reserve(corners.size());
            for (const Vec3& c : corners) {
                loop.push_back(corner_vertex(c));
            }
            loops.push_back(std::move(loop));
        }
        return {};
    }

    static double corner_along(const SideFrame& f, int edge) noexcept {
        switch (edge) {
        case 0:
            return f.u0;
        case 1:
            return f.v0;
        case 2:
            return -f.u1;
        default:
            return -f.v1;
        }
    }

    // Corners strictly between two places on the outline, walking counter-clockwise from `from`.
    static std::vector<int> corners_between(const SideFrame& f, std::pair<int, double> from,
                                            std::pair<int, double> to) {
        std::vector<int> out;
        const bool wraps = !(from < to);
        for (int step = 1; step <= 4; ++step) {
            const int c = (from.first + step) % 4;
            const std::pair<int, double> at{c, corner_along(f, c)};
            const bool beyond_from = wraps ? (at > from || at < to) : (at > from && at < to);
            if (!beyond_from) {
                break;
            }
            out.push_back(c);
        }
        return out;
    }

    [[nodiscard]] bool is_inside(const Vec3& corner) const noexcept {
        return (inside_ & (1U << corner_index(box_, corner))) != 0;
    }

    std::uint32_t corner_vertex(const Vec3& p) {
        std::optional<std::uint32_t>& at = corner_vertices_.at(corner_index(box_, p));
        if (at) {
            return *at;
        }
        const auto added = static_cast<std::uint32_t>(out_.positions.size());
        out_.positions.push_back(p);
        at = added;
        return added;
    }

    Status triangulate(const SideFrame& f, const std::vector<std::vector<std::uint32_t>>& loops) {
        if (loops.empty()) {
            return {};
        }
        manifold::PolygonsIdx polys;
        for (const auto& loop : loops) {
            manifold::SimplePolygonIdx poly;
            for (const std::uint32_t v : loop) {
                poly.push_back({.pos = f.flat(out_.positions.at(v)), .idx = static_cast<int>(v)});
            }
            polys.push_back(std::move(poly));
        }
        const std::vector<manifold::ivec3> tris = manifold::TriangulateIdx(polys);
        for (const manifold::ivec3& t : tris) {
            if (t.x < 0 || t.y < 0 || t.z < 0) {
                return make_error(ErrorCode::Unknown, "a side's fill has a negative corner");
            }
            out_.triangles.push_back(
                {.corners = {static_cast<std::uint32_t>(t.x), static_cast<std::uint32_t>(t.y),
                             static_cast<std::uint32_t>(t.z)},
                 .material = closing_});
        }
        return {};
    }

    const BoxBounds& box_;
    CornerMask inside_;
    MaterialId closing_;
    TriangleMesh out_;
    std::array<std::optional<std::uint32_t>, 8> corner_vertices_{};
};

} // namespace

Result<TriangleMesh> close_in_box(const TriangleMesh& sheet, const BoxBounds& box,
                                  CornerMask inside, MaterialId closing) {
    if (auto valid = validate(sheet); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    if (std::ranges::any_of(sheet.triangles,
                            [&](const Triangle& t) { return t.material == closing; })) {
        return make_error(ErrorCode::InvalidArgument,
                          "a sheet already holds faces of the material that closes it");
    }
    return Closer(sheet, box, inside, closing).run();
}

namespace {

bool on_box_corner(const Vec3& p, const BoxBounds& box) noexcept {
    return (p.x == box.min.x || p.x == box.max.x) && (p.y == box.min.y || p.y == box.max.y) &&
           (p.z == box.min.z || p.z == box.max.z);
}

// Puts the vertices of faces filling the box's sides back on the side each face lies in.
Status onto_sides(TriangleMesh& m, const BoxBounds& box, MaterialId closing) {
    // Far above rounding at the box's distance from the origin, far below any real feature.
    double reach = 0.0;
    for (int axis = 0; axis < 3; ++axis) {
        reach = std::max({reach, std::abs(coord(box.min, axis)), std::abs(coord(box.max, axis)),
                          coord(box.max, axis) - coord(box.min, axis)});
    }
    const double tolerance = reach * 1e-9;
    for (const Triangle& t : m.triangles) {
        if (t.material != closing) {
            continue;
        }
        int best = -1;
        double off = HUGE_VAL;
        for (int s = 0; s < sides; ++s) {
            double worst = 0.0;
            for (const std::uint32_t c : t.corners) {
                worst = std::max(worst, std::abs(inward(box, s, m.positions.at(c))));
            }
            if (worst < off) {
                off = worst;
                best = s;
            }
        }
        if (!(off <= tolerance)) {
            return make_error(
                ErrorCode::InvalidArgument,
                std::format("a closing face lies {} m off every side of its box", off));
        }
        for (const std::uint32_t c : t.corners) {
            set_coord(m.positions.at(c), axis_of(best), value_of(box, best));
        }
    }
    return {};
}

// The faces of other materials, over the vertices they use.
TriangleMesh without(const TriangleMesh& m, MaterialId closing) {
    constexpr std::uint32_t unused = std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> remap(m.positions.size(), unused);
    TriangleMesh out;
    for (const Triangle& t : m.triangles) {
        if (t.material == closing) {
            continue;
        }
        Triangle kept = t;
        for (std::uint32_t& c : kept.corners) {
            if (remap.at(c) == unused) {
                remap.at(c) = static_cast<std::uint32_t>(out.positions.size());
                out.positions.push_back(m.positions.at(c));
            }
            c = remap.at(c);
        }
        out.triangles.push_back(kept);
    }
    return out;
}

} // namespace

Result<BoxSheet> open_in_box(const TriangleMesh& closed, const BoxBounds& box, MaterialId closing) {
    TriangleMesh m = closed;
    if (auto placed = onto_sides(m, box, closing); !placed) {
        return std::unexpected{std::move(placed.error())};
    }
    BoxSheet out{.sheet = without(m, closing)};
    // Corners the sheet itself passes through lie on the surface, neither inside nor out.
    if (std::ranges::any_of(out.sheet.positions,
                            [&](const Vec3& p) { return on_box_corner(p, box); })) {
        return make_error(ErrorCode::Unsupported,
                          "a surface passes exactly through a corner of its box");
    }
    for (const Vec3& p : m.positions) {
        if (on_box_corner(p, box)) {
            out.inside = static_cast<CornerMask>(out.inside | (1U << corner_index(box, p)));
        }
    }
    return out;
}

} // namespace ws::mesh
