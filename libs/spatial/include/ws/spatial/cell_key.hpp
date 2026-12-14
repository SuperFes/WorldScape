#pragma once

#include <ws/core/assert.hpp>
#include <ws/core/u128.hpp>
#include <ws/spatial/morton.hpp>

#include <compare>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>

namespace ws::spatial {

// Depth 42 uses 126 Morton bits plus the sentinel: the most a 128-bit key holds.
inline constexpr std::uint8_t max_depth = 42;

// A cell addressed by depth and integer position; each axis is in [0, 2^depth).
struct CellCoord {
    std::uint8_t depth = 0;
    std::uint64_t x = 0;
    std::uint64_t y = 0;
    std::uint64_t z = 0;

    friend constexpr bool operator==(const CellCoord&, const CellCoord&) noexcept = default;
};

class CellKey;

// Inclusive range of same-depth keys; contiguous in key order.
struct KeyRange {
    U128 first;
    U128 last;

    [[nodiscard]] constexpr bool contains(const CellKey& key) const noexcept;
};

// Octree cell key: the cell's Morton code with a sentinel bit above it at bit 3*depth, so depth
// is implicit and keys of every depth share one space. Root is the lone sentinel (1).
//
// Ordering is numeric. Within a depth that is Morton order, and the descendants of a cell at any
// deeper depth form one contiguous range, which is what range scans over stored chunks rely on.
// Shallower keys sort before deeper ones.
//
// Keys are relative to an octree frame (see OctreeFrame); they carry no planet identity.
class CellKey {
public:
    constexpr CellKey() noexcept = default;

    [[nodiscard]] static constexpr CellKey root() noexcept { return CellKey{}; }

    // nullopt when depth > max_depth or an axis is outside [0, 2^depth).
    [[nodiscard]] static constexpr std::optional<CellKey> from_coord(CellCoord c) noexcept {
        if (c.depth > max_depth) {
            return std::nullopt;
        }
        const std::uint64_t extent = std::uint64_t{1} << c.depth;
        if (c.x >= extent || c.y >= extent || c.z >= extent) {
            return std::nullopt;
        }
        const U128 code = morton_encode(MortonAxes{.x = c.x, .y = c.y, .z = c.z});
        return CellKey{code | U128::bit(3U * c.depth)};
    }

    // Validates bits from storage or the network: nullopt unless they form a key.
    [[nodiscard]] static constexpr std::optional<CellKey> from_bits(U128 bits) noexcept {
        const unsigned width = bits.bit_width();
        if (width == 0 || (width - 1) % 3 != 0) {
            return std::nullopt;
        }
        return CellKey{bits};
    }

    [[nodiscard]] constexpr U128 bits() const noexcept { return bits_; }

    [[nodiscard]] constexpr std::uint8_t depth() const noexcept {
        return static_cast<std::uint8_t>((bits_.bit_width() - 1) / 3);
    }

    [[nodiscard]] constexpr bool is_root() const noexcept { return bits_ == U128::from(1); }

    [[nodiscard]] constexpr CellCoord coord() const noexcept {
        const std::uint8_t d = depth();
        const MortonAxes a = morton_decode(bits_ ^ U128::bit(3U * d));
        return CellCoord{.depth = d, .x = a.x, .y = a.y, .z = a.z};
    }

    // Position within the parent (+x = 1, +y = 2, +z = 4). The root has none.
    [[nodiscard]] constexpr std::uint8_t octant() const {
        WS_ASSERT(!is_root(), "the root cell has no octant");
        return static_cast<std::uint8_t>(bits_.lo & 7U);
    }

    [[nodiscard]] constexpr std::optional<CellKey> parent() const noexcept {
        if (is_root()) {
            return std::nullopt;
        }
        return CellKey{bits_ >> 3U};
    }

    // nullopt at max_depth; octant must be below 8.
    [[nodiscard]] constexpr std::optional<CellKey> child(std::uint8_t octant) const {
        WS_ASSERT(octant < 8, "octant out of range");
        if (depth() >= max_depth) {
            return std::nullopt;
        }
        return CellKey{(bits_ << 3U) | U128::from(octant)};
    }

    // The enclosing cell at `at_depth`; nullopt when that is deeper than this cell.
    [[nodiscard]] constexpr std::optional<CellKey> ancestor(std::uint8_t at_depth) const noexcept {
        const std::uint8_t d = depth();
        if (at_depth > d) {
            return std::nullopt;
        }
        return CellKey{bits_ >> (3U * static_cast<unsigned>(d - at_depth))};
    }

    // True when `other` is this cell or lies inside it.
    [[nodiscard]] constexpr bool contains(CellKey other) const noexcept {
        return other.ancestor(depth()) == *this;
    }

    // All descendants at `at_depth`; nullopt when that is shallower than this cell or beyond
    // max_depth.
    [[nodiscard]] constexpr std::optional<KeyRange>
    descendants(std::uint8_t at_depth) const noexcept {
        const std::uint8_t d = depth();
        if (at_depth < d || at_depth > max_depth) {
            return std::nullopt;
        }
        const unsigned shift = 3U * static_cast<unsigned>(at_depth - d);
        const U128 first = bits_ << shift;
        return KeyRange{.first = first, .last = first | U128::low_mask(shift)};
    }

    friend constexpr bool operator==(const CellKey&, const CellKey&) noexcept = default;
    friend constexpr std::strong_ordering operator<=>(const CellKey& a, const CellKey& b) noexcept {
        return a.bits_ <=> b.bits_;
    }

    // "d<depth>(x,y,z)", for logs and reports.
    [[nodiscard]] std::string to_string() const;

private:
    explicit constexpr CellKey(U128 bits) noexcept : bits_(bits) {}

    U128 bits_ = U128::from(1);
};

constexpr bool KeyRange::contains(const CellKey& key) const noexcept {
    return first <= key.bits() && key.bits() <= last;
}

[[nodiscard]] constexpr std::uint8_t octant_of(bool plus_x, bool plus_y, bool plus_z) noexcept {
    return static_cast<std::uint8_t>((plus_x ? 1U : 0U) | (plus_y ? 2U : 0U) | (plus_z ? 4U : 0U));
}

} // namespace ws::spatial

// For unordered containers only: iteration order of a hash container is never deterministic, so
// anything that must be reproducible iterates in key order instead.
template <>
struct std::hash<ws::spatial::CellKey> {
    [[nodiscard]] std::size_t operator()(const ws::spatial::CellKey& key) const noexcept {
        // splitmix64 finaliser over both halves.
        const auto mix = [](std::uint64_t v) {
            v ^= v >> 30U;
            v *= 0xBF58476D1CE4E5B9ULL;
            v ^= v >> 27U;
            v *= 0x94D049BB133111EBULL;
            v ^= v >> 31U;
            return v;
        };
        const ws::U128 bits = key.bits();
        return static_cast<std::size_t>(mix(bits.lo ^ mix(bits.hi)));
    }
};
