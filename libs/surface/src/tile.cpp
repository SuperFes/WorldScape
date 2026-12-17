#include <ws/surface/tile.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <limits>
#include <span>
#include <vector>

namespace ws::surface {

using dmath::Vec3;
using geodesic::Lattice;
using LatticeTriangle = Lattice::Triangle;
using LatticeVertex = Lattice::Vertex;

namespace {

Lattice lattice_at(int level) {
    WS_ASSERT(level >= 0, "tiles lie within the lattice's levels");
    WS_ASSERT(level <= Lattice::max_level, "tiles lie within the lattice's levels");
    return Lattice::create(level).value();
}

// Face coordinates, at `scale` times the tile's frequency, of the point (a, b) of the tile's own
// frame: corner 0 at (0, 0), corner 1 at (scale, 0), corner 2 at (0, scale).
std::array<std::uint32_t, 2> face_point(const LatticeTriangle& t, std::uint32_t scale,
                                        std::uint32_t a, std::uint32_t b) {
    if (!t.down) {
        return {(t.i * scale) + a, (t.j * scale) + b};
    }
    return {((t.i + 1) * scale) - b, (t.j * scale) + a + b};
}

double angle_between(const Vec3& a, const Vec3& b) noexcept {
    return dmath::atan2(dmath::length(dmath::cross(a, b)), dmath::dot(a, b));
}

constexpr std::uint32_t unused = std::numeric_limits<std::uint32_t>::max();

// The tile's points in its own frame at twice its mesh's steps, so the sides' finer vertices have
// names too; each point taken is given the next vertex.
class Points {
public:
    explicit Points(std::uint32_t across)
        : across_(across), index_(std::size_t{across + 1} * (across + 1), unused) {}

    std::uint32_t take(std::uint32_t a, std::uint32_t b) {
        std::uint32_t& at = index_.at((std::size_t{a} * (across_ + 1)) + b);
        if (at == unused) {
            at = static_cast<std::uint32_t>(taken_.size());
            taken_.push_back({a, b});
        }
        return at;
    }
    [[nodiscard]] std::uint32_t at(std::uint32_t a, std::uint32_t b) const {
        return index_.at((std::size_t{a} * (across_ + 1)) + b);
    }
    [[nodiscard]] std::span<const std::array<std::uint32_t, 2>> taken() const noexcept {
        return taken_;
    }

private:
    std::uint32_t across_;
    std::vector<std::uint32_t> index_;
    std::vector<std::array<std::uint32_t, 2>> taken_;
};

using Corners = std::array<std::uint32_t, 3>;

// A facet split to take in the vertices in the middle of its sides, side k running from corner k
// to corner k + 1, where `middles` holds one rather than `unused`; it keeps its winding.
void split_facet(std::vector<Corners>& out, const Corners& c, const Corners& middles) {
    const auto split = static_cast<std::size_t>(
        std::ranges::count_if(middles, [](std::uint32_t v) { return v != unused; }));
    if (split == 0) {
        out.push_back(c);
        return;
    }
    if (split == 3) {
        const Corners& m = middles;
        out.push_back({c[0], m[0], m[2]});
        out.push_back({m[0], c[1], m[1]});
        out.push_back({m[2], m[1], c[2]});
        out.push_back({m[0], m[1], m[2]});
        return;
    }
    // Turned so that a lone split side comes first, or a lone whole side last.
    std::size_t turn = 0;
    const auto is_split = [&](std::size_t side) { return middles.at(side % 3) != unused; };
    while (split == 1 ? !is_split(turn) : is_split(turn + 2)) {
        ++turn;
    }
    const Corners r{c.at(turn), c.at((turn + 1) % 3), c.at((turn + 2) % 3)};
    const Corners m{middles.at(turn), middles.at((turn + 1) % 3), middles.at((turn + 2) % 3)};
    if (split == 1) {
        out.push_back({r[0], m[0], r[2]});
        out.push_back({m[0], r[1], r[2]});
        return;
    }
    out.push_back({m[0], r[1], m[1]});
    out.push_back({r[0], m[0], m[1]});
    out.push_back({r[0], m[1], r[2]});
}

// The facets of a tile split `steps` times along each side, in its own frame at twice that.
std::vector<Corners> facets(Points& points, std::uint32_t steps, const std::array<bool, 3>& finer) {
    std::vector<Corners> out;
    const auto at = [&](std::uint32_t a, std::uint32_t b) { return points.take(2 * a, 2 * b); };
    for (std::uint32_t a = 0; a < steps; ++a) {
        for (std::uint32_t b = 0; a + b < steps; ++b) {
            Corners m{unused, unused, unused};
            if (finer[0] && b == 0) {
                m[0] = points.take((2 * a) + 1, 0);
            }
            if (finer[1] && a + b + 1 == steps) {
                m[1] = points.take((2 * a) + 1, (2 * b) + 1);
            }
            if (finer[2] && a == 0) {
                m[2] = points.take(0, (2 * b) + 1);
            }
            split_facet(out, {at(a, b), at(a + 1, b), at(a, b + 1)}, m);
            if (a + b + 2 <= steps) {
                out.push_back({at(a + 1, b), at(a + 1, b + 1), at(a, b + 1)});
            }
        }
    }
    return out;
}

// The middle of each edge of the tile's facets not already a vertex, with the edge's ends, in the
// tile's frame at twice its steps.
struct Midpoint {
    std::array<std::uint32_t, 2> middle;
    std::array<std::array<std::uint32_t, 2>, 2> ends;
};

std::vector<Midpoint> midpoints(std::uint32_t steps, const std::array<bool, 3>& finer) {
    std::vector<Midpoint> out;
    for (std::uint32_t a = 0; a < steps; ++a) {
        for (std::uint32_t b = 0; a + b < steps; ++b) {
            const std::uint32_t x = 2 * a;
            const std::uint32_t y = 2 * b;
            if (!finer[0] || b != 0) {
                out.push_back({.middle = {x + 1, y}, .ends = {{{x, y}, {x + 2, y}}}});
            }
            if (!finer[1] || a + b + 1 != steps) {
                out.push_back({.middle = {x + 1, y + 1}, .ends = {{{x + 2, y}, {x, y + 2}}}});
            }
            if (!finer[2] || a != 0) {
                out.push_back({.middle = {x, y + 1}, .ends = {{{x, y}, {x, y + 2}}}});
            }
        }
    }
    return out;
}

// How far out along `d` the straight edge from p to q lies; d must lie in the plane through the
// centre holding them.
double chord_along(const Vec3& p, const Vec3& q, const Vec3& d) noexcept {
    const Vec3 across = dmath::cross(dmath::cross(p, q), q - p);
    return dmath::dot(p, across) / dmath::dot(d, across);
}

struct Sampled {
    Vec3 position;
    mesh::MaterialId beneath = 0;
};

// The field made ready over a tile's directions.
model::Evaluator over_tile(const model::Evaluator& field, const TileKey& key) {
    const auto c = corners(key);
    Vec3 sum;
    for (const LatticeVertex& v : c) {
        sum = sum + Lattice::direction(v);
    }
    const Vec3 axis = dmath::normalized(sum);
    double cone = 0.0;
    for (const LatticeVertex& v : c) {
        cone = std::max(cone, angle_between(axis, Lattice::direction(v)));
    }
    // The tile's arcs bulge no further from the axis than its corners; a little more allows for
    // rounding in the directions.
    return field.within(
        model::Sector{.axis = axis, .cone = cone * (1.0 + 1.0e-9), .radii = field.region().radii});
}

class TileSampler {
public:
    TileSampler(const model::Evaluator& field, const TileKey& key, int fine_level)
        : key_(key), fine_(lattice_at(fine_level)),
          scale_(std::uint32_t{1} << static_cast<unsigned>(fine_level - key.level)),
          local_(over_tile(field, key)) {}

    [[nodiscard]] Vec3 direction(const std::array<std::uint32_t, 2>& p) const {
        const auto f = face_point(key_.triangle, scale_, p[0], p[1]);
        return Lattice::direction(fine_.vertex(key_.triangle.face, f[0], f[1]));
    }

    [[nodiscard]] Result<Sampled> sample(const std::array<std::uint32_t, 2>& p) const {
        const Vec3 d = direction(p);
        const auto g = local_.surface(d, 0.25 * local_.spacing());
        if (!g) {
            return make_error(ErrorCode::NotFound,
                              "no ground found on a tile: outside the field's radii, or no height "
                              "field there");
        }
        return Sampled{.position = d * g->radius, .beneath = g->beneath.material};
    }

private:
    TileKey key_;
    Lattice fine_;
    std::uint32_t scale_;
    model::Evaluator local_;
};

// `points` in the sampler's frame, each at `positions` of its index.
Result<double> estimate_error(const TileSampler& sampler, std::uint32_t steps,
                              const std::array<bool, 3>& finer, const Points& points,
                              const std::vector<Vec3>& positions) {
    double worst = 0.0;
    for (const Midpoint& m : midpoints(steps, finer)) {
        auto middle = sampler.sample(m.middle);
        if (!middle) {
            return std::unexpected{std::move(middle.error())};
        }
        const Vec3& p = positions.at(points.at(m.ends[0][0], m.ends[0][1]));
        const Vec3& q = positions.at(points.at(m.ends[1][0], m.ends[1][1]));
        const double chord = chord_along(p, q, sampler.direction(m.middle));
        worst = std::max(worst, std::abs(dmath::length(middle->position) - chord));
    }
    return worst;
}

} // namespace

TileKey root_tile(std::uint8_t face) noexcept {
    return {.level = 0, .triangle = {.face = face, .down = false, .i = 0, .j = 0}};
}

std::array<TileKey, 4> children(const TileKey& key) {
    WS_ASSERT(key.level < Lattice::max_level, "the finest lattice's tiles do not split");
    const auto level = static_cast<std::uint8_t>(key.level + 1);
    const LatticeTriangle& t = key.triangle;
    const std::uint32_t i = 2 * t.i;
    const std::uint32_t j = 2 * t.j;
    const auto at = [&](bool down, std::uint32_t ci, std::uint32_t cj) {
        return TileKey{.level = level,
                       .triangle = {.face = t.face, .down = down, .i = ci, .j = cj}};
    };
    if (!t.down) {
        return {at(false, i, j), at(false, i + 1, j), at(false, i, j + 1), at(true, i, j)};
    }
    return {at(true, i + 1, j), at(true, i + 1, j + 1), at(true, i, j + 1),
            at(false, i + 1, j + 1)};
}

TileKey parent(const TileKey& key) {
    WS_ASSERT(key.level > 0, "a root tile has no parent");
    const LatticeTriangle& t = key.triangle;
    // Halving a child's coordinates gives its parent's; which of the parent's four it was tells
    // which way the parent points.
    const std::uint32_t pi = t.i / 2;
    const std::uint32_t pj = t.j / 2;
    const std::uint32_t i = t.i % 2;
    const std::uint32_t j = t.j % 2;
    const bool down = t.down ? (i + j != 0) : (i + j == 2);
    return {.level = static_cast<std::uint8_t>(key.level - 1),
            .triangle = {.face = t.face, .down = down, .i = pi, .j = pj}};
}

std::array<LatticeVertex, 3> corners(const TileKey& key) {
    return lattice_at(key.level).corners(key.triangle);
}

std::array<TileKey, 3> neighbours(const TileKey& key) {
    const Lattice lattice = lattice_at(key.level);
    const auto c = lattice.corners(key.triangle);
    std::array<TileKey, 3> out{};
    for (std::size_t k = 0; k < 3; ++k) {
        const LatticeVertex& from = c.at(k);
        const LatticeVertex& to = c.at((k + 1) % 3);
        bool found = false;
        for (const LatticeTriangle& t : lattice.around(from)) {
            if (t == key.triangle) {
                continue;
            }
            const auto tc = lattice.corners(t);
            if (std::ranges::find(tc, to) != tc.end()) {
                out.at(k) = {.level = key.level, .triangle = t};
                found = true;
                break;
            }
        }
        WS_ASSERT(found, "every side of a tile is shared with one other");
    }
    return out;
}

Result<TileGround> ground_on_tile(const model::Evaluator& field, const TileKey& key,
                                  const TileShape& shape, int full_level) {
    const int level = key.level + shape.steps_log2;
    const bool any_finer = std::ranges::any_of(shape.finer_sides, [](bool f) { return f; });
    if (shape.steps_log2 < 0 || level > full_level || (any_finer && level + 1 > full_level) ||
        full_level > Lattice::max_level) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("a tile of level {} split 2^{} times, finer sides {}, lies "
                                      "beyond the full-detail level {}",
                                      key.level, shape.steps_log2, any_finer, full_level));
    }
    const auto steps = std::uint32_t{1} << static_cast<unsigned>(shape.steps_log2);
    const bool estimate = level < full_level;
    const TileSampler sampler(field, key, any_finer || estimate ? level + 1 : level);
    // In the sampler's frame a step of the mesh is two, or one when sampled at its own level.
    const std::uint32_t frame = any_finer || estimate ? 2 : 1;

    Points points(2 * steps);
    const std::vector<Corners> made = facets(points, steps, shape.finer_sides);

    TileGround out;
    std::vector<mesh::MaterialId> beneath;
    out.ground.positions.reserve(points.taken().size());
    beneath.reserve(points.taken().size());
    for (const auto& p : points.taken()) {
        auto s = sampler.sample({p[0] * frame / 2, p[1] * frame / 2});
        if (!s) {
            return std::unexpected{std::move(s.error())};
        }
        out.ground.positions.push_back(s->position);
        beneath.push_back(s->beneath);
    }
    out.ground.triangles.reserve(made.size());
    for (const Corners& c : made) {
        const mesh::MaterialId second = beneath.at(c[1]);
        out.ground.triangles.push_back(
            {.corners = c, .material = second == beneath.at(c[2]) ? second : beneath.at(c[0])});
    }
    if (estimate) {
        auto error =
            estimate_error(sampler, steps, shape.finer_sides, points, out.ground.positions);
        if (!error) {
            return std::unexpected{std::move(error.error())};
        }
        out.error = *error;
    }
    return out;
}

} // namespace ws::surface
