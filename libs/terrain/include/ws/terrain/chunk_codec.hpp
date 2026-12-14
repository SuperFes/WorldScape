#pragma once

#include <ws/core/result.hpp>
#include <ws/terrain/chunk.hpp>
#include <ws/zstd/zstd.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::terrain {

// The binary form of a chunk, shared by storage and the network. Little-endian:
//
//   offset  size  field
//        0     4  magic "WSCK"
//        4     2  format version
//        6     1  encoding: 0 uniform, 1 dense
//        7     1  chunk_log2
//        8    16  cell key, high word then low word
//       24     4  stamp.generator
//       28     8  stamp.edit_sequence
//       36     4  payload size
//       40     4  CRC-32C of bytes [0, 40) followed by the payload
//       44     -  payload
//
// A uniform payload is one sample: distance (i16) then material (u16). A dense payload is one
// zstd frame of four byte planes over all samples in index order: distance deltas low bytes,
// distance deltas high bytes, material low bytes, material high bytes. Deltas and byte planes
// turn smooth fields into long runs, which is most of why chunks compress well.
inline constexpr std::uint16_t chunk_format_version = 1;
inline constexpr std::size_t chunk_header_size = 44;

class ChunkCodec {
public:
    [[nodiscard]] static Result<ChunkCodec> create(int level = zstd::default_level);

    // A chunk whose samples are all equal is written uniform, however it is stored.
    [[nodiscard]] Result<std::vector<std::byte>> encode(const Chunk& chunk);

    // Safe on untrusted input from files or the network: the checksum is verified before anything
    // is decompressed and every field is validated. Damage is Corrupt; a newer format or chunk
    // size is Unsupported; anything that is not a chunk at all is Parse.
    [[nodiscard]] Result<Chunk> decode(std::span<const std::byte> data);

private:
    ChunkCodec(zstd::Compressor compressor, zstd::Decompressor decompressor) noexcept
        : compressor_{std::move(compressor)}, decompressor_{std::move(decompressor)} {}

    zstd::Compressor compressor_;
    zstd::Decompressor decompressor_;
};

} // namespace ws::terrain
