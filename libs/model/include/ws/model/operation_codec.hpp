#pragma once

#include <ws/core/result.hpp>
#include <ws/model/operation.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::model {

// How operations are written into the edit log and sent over the network: a kind, which the log
// keeps beside the payload, and a little-endian payload starting with its format version.
//
//   shape:    u8 tag (0 sphere: centre xyz, radius; 1 capsule: a xyz, b xyz, radius), f64 each
//   ShapeOp:  version, u8 combine, u16 material, f64 blend, shape
//   ramp:     u8 stop count, then per stop f64 height, scale
//   warp:     u64 seed, f64 amplitude, wavelength, u8 octaves
//   Displace: version, u8 anchor, u8 pattern, u8 octaves, u64 seed, f64 amplitude, wavelength,
//             gain, reference radius, ramp, warp
//   Paint:    version, u16 material, shape
//   Uplift:   version, f64 height, reference radius, band, u32 vertex count, then per vertex
//             f64 direction xyz, width; then warp
//   SurfacePaint: version, u16 material, u8 octaves, u64 seed, f64 depth, reference radius, band,
//             wavelength, u32 loop vertex count, then per vertex f64 direction xyz, width; then
//             the same for the course
//   Valley:   version, f64 reference radius, top radius, u32 vertex count, then per vertex f64
//             direction xyz, width, bed radius, floor, rise
//   Hollow:   version, f64 reference radius, band, u32 vertex count, then per vertex f64
//             direction xyz, width, depth, floor
//   Erode:    version, u8 octaves, u64 seed, f64 amplitude, wavelength, gain, full slope, foot
//             height, peak height, reference radius, ramp
//
// Doubles are written as their IEEE bits, so a decoded operation is the one encoded, bit for bit.
enum class OperationKind : std::uint8_t {
    Boolean = 1,
    Displace = 2,
    Paint = 3,
    Uplift = 4,
    SurfacePaint = 5,
    Valley = 6,
    Hollow = 7,
    Erode = 8,
};

inline constexpr std::uint8_t operation_format_version = 5;
// The oldest version still decoded: version 2 surface paints carry no course.
inline constexpr std::uint8_t oldest_operation_format_version = 2;

struct EncodedOperation {
    OperationKind kind = OperationKind::Boolean;
    std::vector<std::byte> payload;

    friend bool operator==(const EncodedOperation&, const EncodedOperation&) = default;
};

// InvalidArgument for an operation that is not valid.
[[nodiscard]] Result<EncodedOperation> encode(const Operation& op);

// Safe on untrusted input. An unknown kind or newer version is Unsupported, a short payload is
// Parse, and trailing bytes or values no valid operation has are Corrupt.
[[nodiscard]] Result<Operation> decode(std::uint16_t kind, std::span<const std::byte> payload);

} // namespace ws::model
