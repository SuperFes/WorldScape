#pragma once

#include <ws/spatial/cell_key.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace ws::spatial {

// Displacement between same-depth cells, in cells.
struct CellStep {
    std::int64_t dx = 0;
    std::int64_t dy = 0;
    std::int64_t dz = 0;

    friend constexpr bool operator==(const CellStep&, const CellStep&) noexcept = default;
};

// The same-depth cell displaced by `step`; nullopt when it falls outside the root.
[[nodiscard]] std::optional<CellKey> offset_cell(CellKey key, CellStep step) noexcept;

enum class Face : std::uint8_t { NegX, PosX, NegY, PosY, NegZ, PosZ };

inline constexpr std::array<Face, 6> all_faces{Face::NegX, Face::PosX, Face::NegY,
                                               Face::PosY, Face::NegZ, Face::PosZ};

[[nodiscard]] constexpr Face opposite(Face face) noexcept {
    // Faces pair up as (Neg, Pos) per axis, so flipping the low bit swaps them.
    return static_cast<Face>(static_cast<std::uint8_t>(face) ^ 1U);
}

[[nodiscard]] constexpr CellStep step_of(Face face) noexcept {
    const std::int64_t sign = (static_cast<std::uint8_t>(face) & 1U) != 0 ? 1 : -1;
    switch (face) {
    case Face::NegX:
    case Face::PosX:
        return CellStep{.dx = sign};
    case Face::NegY:
    case Face::PosY:
        return CellStep{.dy = sign};
    case Face::NegZ:
    case Face::PosZ:
        return CellStep{.dz = sign};
    }
    return CellStep{};
}

[[nodiscard]] inline std::optional<CellKey> face_neighbour(CellKey key, Face face) noexcept {
    return offset_cell(key, step_of(face));
}

namespace detail {

constexpr int axes_moved(CellStep s) noexcept {
    return (s.dx != 0 ? 1 : 0) + (s.dy != 0 ? 1 : 0) + (s.dz != 0 ? 1 : 0);
}

// Cell i of the 3x3x3 block around the origin, x fastest.
constexpr CellStep block_step(int i) noexcept {
    return CellStep{.dx = (i % 3) - 1, .dy = ((i / 3) % 3) - 1, .dz = (i / 9) - 1};
}

[[nodiscard]] constexpr std::array<CellStep, 26> make_neighbour_steps() noexcept {
    std::array<CellStep, 26> out{};
    std::size_t next = 0;
    for (int moved = 1; moved <= 3; ++moved) {
        for (int i = 0; i < 27; ++i) {
            if (axes_moved(block_step(i)) == moved) {
                out.at(next++) = block_step(i);
            }
        }
    }
    return out;
}

} // namespace detail

// Every step to a cell sharing a face, edge or corner: 6 face steps, then 12 edge steps, then 8
// corner steps, each group in z-major, x-minor order.
inline constexpr std::array<CellStep, 26> neighbour_steps = detail::make_neighbour_steps();
inline constexpr std::size_t face_step_count = 6;
inline constexpr std::size_t edge_step_count = 12;
inline constexpr std::size_t corner_step_count = 8;

} // namespace ws::spatial
