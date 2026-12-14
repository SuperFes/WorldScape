#pragma once

#include <ws/core/result.hpp>
#include <ws/planet/fields.hpp>
#include <ws/zstd/zstd.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace ws::planet {

// The binary form of planet fields, shared by storage and the network. Little-endian:
//
//   offset  size  field
//        0     4  magic "WSPF"
//        4     2  format version
//        6     2  reserved, zero
//        8     4  grid frequency
//       12     8  source fingerprint
//       20     4  payload size
//       24     4  CRC-32C of bytes [0, 24) followed by the payload
//       28     -  payload
//
// The payload is one zstd frame of byte planes, each over all cells in id order: four for each
// float field (elevation, thickness, age; IEEE bits, low byte first), one for crust type, two for
// plate. Grouping bytes by significance puts the sign, exponent, type and plate bytes, which
// repeat from cell to cell, in long runs; the low mantissa bytes are close to noise.
inline constexpr std::uint16_t fields_format_version = 1;
inline constexpr std::size_t fields_header_size = 28;

class FieldsCodec {
public:
    [[nodiscard]] static Result<FieldsCodec> create(int level = zstd::default_level);

    // InvalidArgument for fields that fail validate().
    [[nodiscard]] Result<std::vector<std::byte>> encode(const PlanetFields& fields);

    // Safe on untrusted input: the checksum is verified before anything is decompressed and the
    // result is validated. Damage is Corrupt; a newer format is Unsupported; anything that is not
    // planet fields at all is Parse.
    [[nodiscard]] Result<PlanetFields> decode(std::span<const std::byte> data);

private:
    FieldsCodec(zstd::Compressor compressor, zstd::Decompressor decompressor) noexcept
        : compressor_{std::move(compressor)}, decompressor_{std::move(decompressor)} {}

    zstd::Compressor compressor_;
    zstd::Decompressor decompressor_;
};

} // namespace ws::planet
