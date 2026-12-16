#pragma once

#include <ws/core/assert.hpp>
#include <ws/dmath/math.hpp>
#include <ws/dmath/vec3.hpp>

#include <array>
#include <cstddef>
#include <numbers>

namespace ws::geodesic::detail {

using dmath::Vec3;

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

inline Icosahedron make_icosahedron() {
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

} // namespace ws::geodesic::detail
