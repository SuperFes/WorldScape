#include <ws/geodesic/grid.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <format>
#include <numbers>
#include <span>
#include <utility>
#include <vector>

namespace ws::geodesic {

using dmath::Vec3;

namespace {

constexpr std::size_t corner_count = 12;
constexpr std::size_t edge_count = 30;
constexpr std::size_t face_count = 20;

struct Icosahedron {
    std::array<Vec3, corner_count> corners{};
    // Corner indices, counter-clockwise seen from outside.
    std::array<std::array<std::size_t, 3>, face_count> faces{};
    // Corner pairs (lower index first) and the reverse lookup.
    std::array<std::array<std::size_t, 2>, edge_count> edges{};
    std::array<std::array<std::size_t, corner_count>, corner_count> edge_of{};
};

Icosahedron make_icosahedron() {
    constexpr double phi = std::numbers::phi;
    Icosahedron ico;
    // (0, +-1, +-phi) and its cyclic permutations.
    std::array<Vec3, corner_count> raw{};
    std::size_t k = 0;
    for (const double a : {-1.0, 1.0}) {
        for (const double b : {-phi, phi}) {
            raw.at(k++) = Vec3{.x = 0.0, .y = a, .z = b};
            raw.at(k++) = Vec3{.x = a, .y = b, .z = 0.0};
            raw.at(k++) = Vec3{.x = b, .y = 0.0, .z = a};
        }
    }
    for (std::size_t i = 0; i < corner_count; ++i) {
        ico.corners.at(i) = dmath::normalized(raw.at(i));
    }
    // Neighbouring corners are 2 apart; the next closest pairs are 2 * phi apart.
    const auto adjacent = [&](std::size_t i, std::size_t j) {
        const Vec3 d = raw.at(i) - raw.at(j);
        return dmath::dot(d, d) < 5.0;
    };
    std::size_t faces = 0;
    std::size_t edges = 0;
    for (auto& row : ico.edge_of) {
        row.fill(edge_count);
    }
    for (std::size_t i = 0; i < corner_count; ++i) {
        for (std::size_t j = i + 1; j < corner_count; ++j) {
            if (!adjacent(i, j)) {
                continue;
            }
            ico.edges.at(edges) = {i, j};
            ico.edge_of.at(i).at(j) = edges;
            ico.edge_of.at(j).at(i) = edges;
            ++edges;
            for (std::size_t m = j + 1; m < corner_count; ++m) {
                if (adjacent(i, m) && adjacent(j, m)) {
                    const bool ccw = dmath::triple(raw.at(i), raw.at(j), raw.at(m)) > 0.0;
                    ico.faces.at(faces++) = ccw ? std::array{i, j, m} : std::array{i, m, j};
                }
            }
        }
    }
    WS_ASSERT(faces == face_count, "icosahedron must have 20 faces");
    WS_ASSERT(edges == edge_count, "icosahedron must have 30 edges");
    return ico;
}

// Solid angle of the spherical triangle with unit corners a, b, c (Van Oosterom and Strackee).
double spherical_area(const Vec3& a, const Vec3& b, const Vec3& c) noexcept {
    const double numerator = std::fabs(dmath::triple(a, b, c));
    const double denominator = 1.0 + dmath::dot(a, b) + dmath::dot(b, c) + dmath::dot(c, a);
    return 2.0 * dmath::atan2(numerator, denominator);
}

// Index of lattice point (i, j), i + j <= n, within one face's triangular lattice.
std::size_t lattice_index(std::size_t n, std::size_t i, std::size_t j) noexcept {
    return (i * (n + 1)) - ((i * (i - 1)) / 2) + j;
}

std::size_t lattice_size(std::size_t n) noexcept {
    return ((n + 1) * (n + 2)) / 2;
}

} // namespace

struct detail::GridParts {
    int frequency = 0;
    std::vector<Vec3> centres;
    std::vector<double> areas;
    std::vector<std::uint32_t> neighbour_offsets;
    std::vector<CellId> neighbour_cells;
    std::vector<Triangle> triangles;
    std::vector<std::array<TriangleId, 3>> adjacent;
    std::vector<TriangleId> cell_triangle;
    std::array<std::array<Vec3, 3>, face_count> face_corners{};
    std::array<Vec3, face_count> face_centres{};
    std::vector<CellId> face_lattice;
};

namespace {

// Cell ids: the 12 corners, then each edge's interior points, then each face's interior points.
// Every point's position is computed once, from one canonical formula, so cells shared by
// faces have exactly one set of bits.
void build_cells(const Icosahedron& ico, std::size_t n, detail::GridParts& p) {
    const std::size_t edge_points = n - 1;
    const std::size_t face_points = n >= 2 ? ((n - 1) * (n - 2)) / 2 : 0;
    const std::size_t edge_base = corner_count;
    const std::size_t face_base = edge_base + (edge_count * edge_points);
    const std::size_t total = face_base + (face_count * face_points);
    p.centres.resize(total);
    const auto dn = static_cast<double>(n);

    for (std::size_t c = 0; c < corner_count; ++c) {
        p.centres[c] = ico.corners.at(c);
    }
    for (std::size_t e = 0; e < edge_count; ++e) {
        const Vec3& lo = ico.corners.at(ico.edges.at(e)[0]);
        const Vec3& hi = ico.corners.at(ico.edges.at(e)[1]);
        for (std::size_t s = 1; s < n; ++s) {
            const auto ds = static_cast<double>(s);
            p.centres[edge_base + (e * edge_points) + (s - 1)] =
                dmath::normalized((lo * (dn - ds)) + (hi * ds));
        }
    }

    p.face_lattice.resize(face_count * lattice_size(n));
    for (std::size_t f = 0; f < face_count; ++f) {
        const auto& corners = ico.faces.at(f);
        const Vec3& a = ico.corners.at(corners[0]);
        const Vec3& b = ico.corners.at(corners[1]);
        const Vec3& c = ico.corners.at(corners[2]);
        p.face_corners.at(f) = {a, b, c};
        p.face_centres.at(f) = dmath::normalized(a + b + c);

        // Point `s` steps along the edge from corner x towards corner y.
        const auto on_edge = [&](std::size_t x, std::size_t y, std::size_t s) {
            const std::size_t e = ico.edge_of.at(x).at(y);
            const bool forward = x < y;
            return edge_base + (e * edge_points) + ((forward ? s : n - s) - 1);
        };
        std::size_t interior = face_base + (f * face_points);
        for (std::size_t i = 0; i <= n; ++i) {
            for (std::size_t j = 0; i + j <= n; ++j) {
                std::size_t id = 0;
                if (i == 0 && j == 0) {
                    id = corners[0];
                } else if (i == n) {
                    id = corners[1];
                } else if (j == n) {
                    id = corners[2];
                } else if (j == 0) {
                    id = on_edge(corners[0], corners[1], i);
                } else if (i == 0) {
                    id = on_edge(corners[0], corners[2], j);
                } else if (i + j == n) {
                    id = on_edge(corners[1], corners[2], j);
                } else {
                    id = interior++;
                    const auto di = static_cast<double>(i);
                    const auto dj = static_cast<double>(j);
                    p.centres[id] = dmath::normalized((a * (dn - di - dj)) + (b * di) + (c * dj));
                }
                p.face_lattice[(f * lattice_size(n)) + lattice_index(n, i, j)] =
                    static_cast<CellId>(id);
            }
        }
    }
}

void build_triangles(std::size_t n, detail::GridParts& p) {
    p.triangles.reserve(face_count * n * n);
    for (std::size_t f = 0; f < face_count; ++f) {
        const std::size_t base = f * lattice_size(n);
        const auto at = [&](std::size_t i, std::size_t j) {
            return p.face_lattice[base + lattice_index(n, i, j)];
        };
        for (std::size_t i = 0; i < n; ++i) {
            for (std::size_t j = 0; i + j < n; ++j) {
                p.triangles.push_back(Triangle{.cells = {at(i, j), at(i + 1, j), at(i, j + 1)}});
                if (i + j + 2 <= n) {
                    p.triangles.push_back(
                        Triangle{.cells = {at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)}});
                }
            }
        }
    }
}

// The triangles around each cell, in CSR form.
struct Incidence {
    std::vector<std::uint32_t> offsets;
    std::vector<TriangleId> triangles;

    [[nodiscard]] std::span<const TriangleId> around(CellId c) const {
        return std::span<const TriangleId>(triangles).subspan(offsets[c],
                                                              offsets[c + 1] - offsets[c]);
    }
};

Incidence build_incidence(const detail::GridParts& p) {
    const std::size_t cells = p.centres.size();
    Incidence inc;
    inc.offsets.assign(cells + 1, 0);
    for (const Triangle& t : p.triangles) {
        for (const CellId c : t.cells) {
            ++inc.offsets[c + 1];
        }
    }
    for (std::size_t c = 0; c < cells; ++c) {
        inc.offsets[c + 1] += inc.offsets[c];
    }
    inc.triangles.resize(inc.offsets.back());
    std::vector<std::uint32_t> fill(inc.offsets.begin(), inc.offsets.end() - 1);
    for (std::size_t t = 0; t < p.triangles.size(); ++t) {
        for (const CellId c : p.triangles[t].cells) {
            inc.triangles[fill[c]++] = static_cast<TriangleId>(t);
        }
    }
    return inc;
}

// The two corners after `c` in a triangle, in CCW order.
std::array<CellId, 2> after(const Triangle& t, CellId c) noexcept {
    std::size_t k = 0;
    while (k < 2 && t.cells.at(k) != c) {
        ++k;
    }
    return {t.cells.at((k + 1) % 3), t.cells.at((k + 2) % 3)};
}

// Each incident triangle (c, x, y) contributes the ring step x -> y; chaining them walks the
// neighbours counter-clockwise.
void build_rings(const Incidence& inc, detail::GridParts& p) {
    const std::size_t cells = p.centres.size();
    p.cell_triangle.resize(cells);
    p.neighbour_offsets.assign(1, 0);
    p.neighbour_cells.reserve(inc.triangles.size());
    for (CellId c = 0; c < cells; ++c) {
        const auto tris = inc.around(c);
        const bool five_or_six = tris.size() == 5 || tris.size() == 6;
        WS_ASSERT(five_or_six, "every cell has 5 or 6 triangles");
        p.cell_triangle[c] = tris.front();
        const CellId start = after(p.triangles[tris.front()], c)[0];
        CellId current = start;
        for (std::size_t step = 0; step < tris.size(); ++step) {
            p.neighbour_cells.push_back(current);
            const auto next = std::ranges::find_if(
                tris, [&](TriangleId t) { return after(p.triangles[t], c)[0] == current; });
            WS_ASSERT(next != tris.end(), "neighbour ring must be connected");
            current = after(p.triangles[*next], c)[1];
        }
        WS_ASSERT(current == start, "neighbour ring must close on itself");
        p.neighbour_offsets.push_back(static_cast<std::uint32_t>(p.neighbour_cells.size()));
    }
}

void build_adjacency(const Incidence& inc, detail::GridParts& p) {
    p.adjacent.resize(p.triangles.size());
    for (std::size_t t = 0; t < p.triangles.size(); ++t) {
        const auto& tc = p.triangles[t].cells;
        for (std::size_t k = 0; k < 3; ++k) {
            const CellId from = tc.at(k);
            const CellId to = tc.at((k + 1) % 3);
            // The triangle holding the reversed edge to -> from.
            const auto around = inc.around(to);
            const auto other = std::ranges::find_if(
                around, [&](TriangleId o) { return after(p.triangles[o], to)[0] == from; });
            WS_ASSERT(other != around.end(), "every triangle edge is shared by two triangles");
            p.adjacent[t].at(k) = *other;
        }
    }
}

// A third of each incident triangle's solid angle.
void compute_areas(detail::GridParts& p) {
    p.areas.assign(p.centres.size(), 0.0);
    for (const Triangle& t : p.triangles) {
        const auto& tc = t.cells;
        const double third =
            spherical_area(p.centres[tc[0]], p.centres[tc[1]], p.centres[tc[2]]) / 3.0;
        for (const CellId c : tc) {
            p.areas[c] += third;
        }
    }
}

} // namespace

Result<Grid> Grid::create(int frequency) {
    if (frequency < 1 || frequency > max_frequency) {
        return make_error(
            ErrorCode::InvalidArgument,
            std::format("geodesic grid frequency {} is outside [1, {}]", frequency, max_frequency));
    }
    const auto n = static_cast<std::size_t>(frequency);
    const Icosahedron ico = make_icosahedron();
    detail::GridParts parts;
    parts.frequency = frequency;
    build_cells(ico, n, parts);
    build_triangles(n, parts);
    const Incidence incidence = build_incidence(parts);
    build_rings(incidence, parts);
    build_adjacency(incidence, parts);
    compute_areas(parts);
    return Grid(std::move(parts));
}

int Grid::frequency_for_cells(std::uint64_t cells) noexcept {
    const auto count = [](std::uint64_t f) { return (10 * f * f) + 2; };
    constexpr auto max_n = static_cast<std::uint64_t>(max_frequency);
    std::uint64_t n = 1;
    while (n < max_n && count(n + 1) <= cells) {
        ++n;
    }
    // count(n) <= cells < count(n + 1) unless clamped; take whichever is closer, ties lower.
    if (n < max_n && cells > count(n) && count(n + 1) - cells < cells - count(n)) {
        ++n;
    }
    return static_cast<int>(n);
}

Grid::Grid(detail::GridParts parts)
    : frequency_(parts.frequency), centres_(std::move(parts.centres)),
      areas_(std::move(parts.areas)), neighbour_offsets_(std::move(parts.neighbour_offsets)),
      neighbour_cells_(std::move(parts.neighbour_cells)), triangles_(std::move(parts.triangles)),
      adjacent_(std::move(parts.adjacent)), cell_triangle_(std::move(parts.cell_triangle)),
      face_corners_(parts.face_corners), face_centres_(parts.face_centres),
      face_lattice_(std::move(parts.face_lattice)) {}

const Vec3& Grid::centre(CellId cell) const {
    WS_ASSERT(cell < centres_.size(), "cell id out of range");
    return centres_[cell];
}

double Grid::area(CellId cell) const {
    WS_ASSERT(cell < areas_.size(), "cell id out of range");
    return areas_[cell];
}

std::span<const CellId> Grid::neighbours(CellId cell) const {
    WS_ASSERT(cell < centres_.size(), "cell id out of range");
    const std::uint32_t begin = neighbour_offsets_[cell];
    return std::span<const CellId>(neighbour_cells_)
        .subspan(begin, neighbour_offsets_[cell + 1] - begin);
}

const Triangle& Grid::triangle(TriangleId id) const {
    WS_ASSERT(id < triangles_.size(), "triangle id out of range");
    return triangles_[id];
}

const std::array<TriangleId, 3>& Grid::adjacent(TriangleId id) const {
    WS_ASSERT(id < adjacent_.size(), "triangle id out of range");
    return adjacent_[id];
}

CellId Grid::first_guess(const Vec3& d) const {
    // A regular icosahedron's spherical faces are exactly the regions nearest their centres.
    std::size_t face = 0;
    double best = dmath::dot(face_centres_[0], d);
    for (std::size_t f = 1; f < face_count; ++f) {
        const double v = dmath::dot(face_centres_.at(f), d);
        if (v > best) {
            best = v;
            face = f;
        }
    }
    // Project onto the face's plane and read the nearest lattice point off its barycentrics.
    const auto& [a, b, c] = face_corners_.at(face);
    const Vec3& normal = face_centres_.at(face);
    const Vec3 q = d * (dmath::dot(a, normal) / dmath::dot(d, normal));
    const Vec3 e1 = b - a;
    const Vec3 e2 = c - a;
    const Vec3 w = q - a;
    const double d11 = dmath::dot(e1, e1);
    const double d12 = dmath::dot(e1, e2);
    const double d22 = dmath::dot(e2, e2);
    const double w1 = dmath::dot(w, e1);
    const double w2 = dmath::dot(w, e2);
    const double den = (d11 * d22) - (d12 * d12);
    const auto n = static_cast<double>(frequency_);
    const double u = std::clamp(((d22 * w1) - (d12 * w2)) / den, 0.0, 1.0);
    const double v = std::clamp(((d11 * w2) - (d12 * w1)) / den, 0.0, 1.0 - u);
    const auto i = static_cast<std::size_t>(std::round(u * n));
    const auto j = std::min(static_cast<std::size_t>(std::round(v * n)),
                            static_cast<std::size_t>(frequency_) - i);
    const auto size = lattice_size(static_cast<std::size_t>(frequency_));
    return face_lattice_[(face * size) + lattice_index(static_cast<std::size_t>(frequency_), i, j)];
}

CellId Grid::nearest(const Vec3& direction) const {
    WS_ASSERT(dmath::dot(direction, direction) > 0.0, "direction must be non-zero");
    // Greedy ascent of (dot, -id), a strict total order, from any start reaches the same cell:
    // on a Delaunay triangulation the nearest-site walk has no other local maximum.
    CellId best = first_guess(direction);
    double best_dot = dmath::dot(centres_[best], direction);
    for (std::size_t steps = 0;; ++steps) {
        WS_ASSERT(steps <= centres_.size(), "nearest-cell walk must terminate");
        CellId next = best;
        double next_dot = best_dot;
        for (const CellId nb : neighbours(best)) {
            const double v = dmath::dot(centres_[nb], direction);
            if (v > next_dot || (v == next_dot && nb < next)) {
                next = nb;
                next_dot = v;
            }
        }
        if (next == best) {
            return best;
        }
        best = next;
        best_dot = next_dot;
    }
}

Location Grid::locate(const Vec3& direction) const {
    TriangleId t = cell_triangle_[nearest(direction)];
    // Visibility walk: cross the edge the direction is most outside of until it is inside all
    // three. Edge k's test value is also the unnormalized weight of the corner opposite it.
    std::array<double, 3> side{};
    for (std::size_t steps = 0;; ++steps) {
        WS_ASSERT(steps <= triangles_.size(), "triangle walk must terminate");
        const auto& tc = triangles_[t].cells;
        std::size_t worst = 0;
        for (std::size_t k = 0; k < 3; ++k) {
            side.at(k) = dmath::triple(centres_[tc.at(k)], centres_[tc.at((k + 1) % 3)], direction);
            if (side.at(k) < side.at(worst)) {
                worst = k;
            }
        }
        if (side.at(worst) >= 0.0) {
            break;
        }
        t = adjacent_[t].at(worst);
    }
    const auto& tc = triangles_[t].cells;
    const double total = side[0] + side[1] + side[2];
    Location loc{.triangle = t, .cells = tc, .weights = {}};
    for (std::size_t k = 0; k < 3; ++k) {
        loc.weights.at((k + 2) % 3) = side.at(k) / total;
    }
    return loc;
}

} // namespace ws::geodesic
