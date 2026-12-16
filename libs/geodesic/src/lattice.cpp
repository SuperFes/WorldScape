#include <ws/geodesic/lattice.hpp>

#include "icosahedron.hpp"

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <format>
#include <ranges>

namespace ws::geodesic {

using dmath::Vec3;

namespace {

const detail::Icosahedron& icosahedron() {
    static const detail::Icosahedron ico = detail::make_icosahedron();
    return ico;
}

double angle_between(const Vec3& a, const Vec3& b) noexcept {
    return dmath::atan2(dmath::length(dmath::cross(a, b)), dmath::dot(a, b));
}

// No lattice edge of frequency 1 is longer than a face's edge seen from the nearest point of its
// plane: the chord between two corners over the plane's distance from the centre.
double longest_edge_of_faces() {
    const detail::Icosahedron& ico = icosahedron();
    const auto& f = ico.faces.front();
    const Vec3& a = ico.corners.at(f[0]);
    const Vec3& b = ico.corners.at(f[1]);
    const Vec3& c = ico.corners.at(f[2]);
    const double chord = dmath::length(b - a);
    const double plane = dmath::length((a + b + c) * (1.0 / 3.0));
    return chord / plane;
}

// A lattice triangle at some level of its face's subdivision, for walking down to finer ones.
struct Node {
    Lattice::Triangle triangle;
    int level = 0;
};

// The four triangles a triangle splits into one level finer.
std::array<Lattice::Triangle, 4> children(const Lattice::Triangle& t) {
    const std::uint32_t i = 2 * t.i;
    const std::uint32_t j = 2 * t.j;
    const std::uint8_t f = t.face;
    if (!t.down) {
        return {Lattice::Triangle{.face = f, .down = false, .i = i, .j = j},
                Lattice::Triangle{.face = f, .down = false, .i = i + 1, .j = j},
                Lattice::Triangle{.face = f, .down = false, .i = i, .j = j + 1},
                Lattice::Triangle{.face = f, .down = true, .i = i, .j = j}};
    }
    return {Lattice::Triangle{.face = f, .down = true, .i = i + 1, .j = j},
            Lattice::Triangle{.face = f, .down = true, .i = i, .j = j + 1},
            Lattice::Triangle{.face = f, .down = true, .i = i + 1, .j = j + 1},
            Lattice::Triangle{.face = f, .down = false, .i = i + 1, .j = j + 1}};
}

// Face-local corners of a triangle, counter-clockwise.
std::array<std::array<std::uint32_t, 2>, 3> local_corners(const Lattice::Triangle& t) {
    const std::uint32_t i = t.i;
    const std::uint32_t j = t.j;
    if (!t.down) {
        return {{{i, j}, {i + 1, j}, {i, j + 1}}};
    }
    return {{{i + 1, j}, {i + 1, j + 1}, {i, j + 1}}};
}

// Direction of a face-local point at frequency n, from its canonical name.
Lattice::Vertex name(std::uint8_t face, std::uint32_t n, std::uint32_t i, std::uint32_t j) {
    WS_ASSERT(face < detail::face_count, "the icosahedron has 20 faces");
    WS_ASSERT(i <= n, "lattice points lie within their face");
    WS_ASSERT(j <= n - i, "lattice points lie within their face");
    const auto& f = icosahedron().faces.at(face);
    std::array<std::pair<std::uint8_t, std::uint32_t>, 3> weighted{
        {{static_cast<std::uint8_t>(f[0]), n - i - j},
         {static_cast<std::uint8_t>(f[1]), i},
         {static_cast<std::uint8_t>(f[2]), j}}};
    std::ranges::sort(weighted);
    Lattice::Vertex v;
    std::size_t used = 0;
    for (const auto& [corner, weight] : weighted) {
        if (weight > 0) {
            v.corners.at(used) = corner;
            v.weights.at(used) = weight;
            ++used;
        }
    }
    return v;
}

Vec3 direction_of(const Lattice::Vertex& v) {
    const detail::Icosahedron& ico = icosahedron();
    Vec3 sum;
    for (std::size_t k = 0; k < v.corners.size(); ++k) {
        if (v.corners.at(k) != Lattice::no_corner) {
            sum = sum + (ico.corners.at(v.corners.at(k)) * static_cast<double>(v.weights.at(k)));
        }
    }
    return dmath::normalized(sum);
}

} // namespace

Result<Lattice> Lattice::create(int level) {
    if (level < 0 || level > max_level) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("lattice level {} is outside 0..{}", level, max_level));
    }
    return Lattice{level};
}

int Lattice::level_for(double angle) noexcept {
    const double longest = longest_edge_of_faces();
    for (int level = 0; level < max_level; ++level) {
        if (std::ldexp(longest, -level) <= angle) {
            return level;
        }
    }
    return max_level;
}

double Lattice::longest_edge() const noexcept {
    return std::ldexp(longest_edge_of_faces(), -level_);
}

Lattice::Vertex Lattice::vertex(std::uint8_t face, std::uint32_t i, std::uint32_t j) const {
    return name(face, frequency(), i, j);
}

std::array<Lattice::Vertex, 3> Lattice::corners(const Triangle& t) const {
    const std::uint32_t n = frequency();
    WS_ASSERT(t.i < n, "lattice triangles lie within their face");
    WS_ASSERT(t.j < n - t.i, "lattice triangles lie within their face");
    if (t.down) {
        WS_ASSERT(t.j < n - t.i - 1, "lattice triangles lie within their face");
    }
    const auto local = local_corners(t);
    return {name(t.face, n, local[0][0], local[0][1]), name(t.face, n, local[1][0], local[1][1]),
            name(t.face, n, local[2][0], local[2][1])};
}

Vec3 Lattice::direction(const Vertex& v) {
    return direction_of(v);
}

std::vector<Lattice::Triangle> Lattice::meeting(const Vec3& axis, double angle) const {
    const Vec3 a = dmath::normalized(axis);
    std::vector<Triangle> out;
    std::vector<Node> pending;
    for (std::size_t f = detail::face_count; f-- > 0;) {
        pending.push_back({.triangle = {.face = static_cast<std::uint8_t>(f)}, .level = 0});
    }
    while (!pending.empty()) {
        const Node node = pending.back();
        pending.pop_back();
        // The cap about the corners' mean through the farthest corner holds the whole triangle,
        // as its edges are great-circle arcs.
        const std::uint32_t n = std::uint32_t{1} << node.level;
        const auto local = local_corners(node.triangle);
        std::array<Vec3, 3> d{};
        for (std::size_t k = 0; k < d.size(); ++k) {
            d.at(k) = direction_of(name(node.triangle.face, n, local.at(k)[0], local.at(k)[1]));
        }
        const Vec3 centre = dmath::normalized(d[0] + d[1] + d[2]);
        double radius = 0.0;
        for (const Vec3& corner : d) {
            radius = std::max(radius, angle_between(centre, corner));
        }
        if (angle_between(centre, a) > radius + angle) {
            continue;
        }
        if (node.level == level_) {
            out.push_back(node.triangle);
            continue;
        }
        const auto split = children(node.triangle);
        for (const Triangle& child : std::views::reverse(split)) {
            pending.push_back({.triangle = child, .level = node.level + 1});
        }
    }
    return out;
}

std::vector<Lattice::Triangle> Lattice::around(const Vertex& v) const {
    const detail::Icosahedron& ico = icosahedron();
    const std::uint32_t n = frequency();
    std::vector<Triangle> out;
    for (std::size_t f = 0; f < detail::face_count; ++f) {
        const auto& corners = ico.faces.at(f);
        // The vertex's weights towards this face's corners, if it lies on the face.
        std::array<std::uint32_t, 3> local{};
        bool on_face = true;
        for (std::size_t k = 0; k < v.corners.size() && on_face; ++k) {
            if (v.corners.at(k) == no_corner) {
                continue;
            }
            const auto* const at = std::ranges::find(corners, std::size_t{v.corners.at(k)});
            if (at == corners.end()) {
                on_face = false;
            } else {
                local.at(static_cast<std::size_t>(at - corners.begin())) = v.weights.at(k);
            }
        }
        if (!on_face) {
            continue;
        }
        const auto face = static_cast<std::uint8_t>(f);
        const std::int64_t i = local[1];
        const std::int64_t j = local[2];
        const auto add = [&](bool down, std::int64_t ti, std::int64_t tj) {
            const std::int64_t room = static_cast<std::int64_t>(n) - (down ? 2 : 1);
            if (ti >= 0 && tj >= 0 && ti + tj <= room) {
                out.push_back({.face = face,
                               .down = down,
                               .i = static_cast<std::uint32_t>(ti),
                               .j = static_cast<std::uint32_t>(tj)});
            }
        };
        add(false, i, j);
        add(false, i - 1, j);
        add(false, i, j - 1);
        add(true, i - 1, j);
        add(true, i, j - 1);
        add(true, i - 1, j - 1);
    }
    return out;
}

} // namespace ws::geodesic
