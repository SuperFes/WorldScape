#include <ws/terrain/chunk_codec.hpp>

#include <ws/core/bytes.hpp>

#include <algorithm>
#include <format>

namespace ws::terrain {

namespace {

constexpr std::uint32_t magic = 0x4B435357U; // "WSCK" read little-endian
constexpr std::size_t crc_offset = 40;
constexpr std::size_t uniform_payload_size = 4;
constexpr std::size_t plane_count = 4;
constexpr std::size_t dense_raw_size = plane_count * chunk_volume;

enum class Encoding : std::uint8_t { Uniform = 0, Dense = 1 };

std::byte low_byte(std::uint16_t v) noexcept {
    return static_cast<std::byte>(v & 0xFFU);
}
std::byte high_byte(std::uint16_t v) noexcept {
    return static_cast<std::byte>(v >> 8U);
}

std::uint16_t join(std::byte low, std::byte high) noexcept {
    return static_cast<std::uint16_t>(std::to_integer<unsigned>(low) |
                                      (std::to_integer<unsigned>(high) << 8U));
}

std::vector<std::byte> to_planes(std::span<const Sample> samples) {
    std::vector<std::byte> raw(dense_raw_size);
    const auto distance_low = std::span{raw}.subspan(0 * chunk_volume, chunk_volume);
    const auto distance_high = std::span{raw}.subspan(1 * chunk_volume, chunk_volume);
    const auto material_low = std::span{raw}.subspan(2 * chunk_volume, chunk_volume);
    const auto material_high = std::span{raw}.subspan(3 * chunk_volume, chunk_volume);
    std::uint16_t previous = 0;
    for (std::size_t i = 0; i < chunk_volume; ++i) {
        const auto distance = static_cast<std::uint16_t>(samples[i].distance);
        const auto delta = static_cast<std::uint16_t>(distance - previous);
        previous = distance;
        distance_low[i] = low_byte(delta);
        distance_high[i] = high_byte(delta);
        material_low[i] = low_byte(samples[i].material);
        material_high[i] = high_byte(samples[i].material);
    }
    return raw;
}

Result<std::vector<Sample>> from_planes(std::span<const std::byte> raw) {
    const auto distance_low = raw.subspan(0 * chunk_volume, chunk_volume);
    const auto distance_high = raw.subspan(1 * chunk_volume, chunk_volume);
    const auto material_low = raw.subspan(2 * chunk_volume, chunk_volume);
    const auto material_high = raw.subspan(3 * chunk_volume, chunk_volume);
    std::vector<Sample> samples(chunk_volume);
    std::uint16_t previous = 0;
    for (std::size_t i = 0; i < chunk_volume; ++i) {
        previous = static_cast<std::uint16_t>(previous + join(distance_low[i], distance_high[i]));
        const auto distance = static_cast<Distance>(previous);
        if (distance < distance_min) {
            return make_error(ErrorCode::Corrupt,
                              std::format("sample {} has distance {}", i, distance));
        }
        samples[i] =
            Sample{.distance = distance, .material = join(material_low[i], material_high[i])};
    }
    return samples;
}

bool all_equal(const ChunkSamples& samples) {
    if (samples.is_uniform()) {
        return true;
    }
    const auto dense = samples.dense();
    return std::ranges::all_of(dense, [first = dense.front()](Sample s) { return s == first; });
}

Sample first_sample(const ChunkSamples& samples) {
    return samples.is_uniform() ? samples.uniform_value() : samples.dense().front();
}

struct Header {
    std::uint16_t version = 0;
    std::uint8_t encoding = 0;
    std::uint8_t log2 = 0;
    U128 key_bits;
    ChunkStamp stamp;
    std::uint32_t payload_size = 0;
    std::uint32_t crc = 0;
};

// Reads the fixed header; the reader is left at the payload.
Result<Header> read_header(ByteReader& reader) {
    if (reader.remaining() < chunk_header_size) {
        return make_error(ErrorCode::Parse,
                          std::format("{} bytes is too short for a chunk", reader.remaining()));
    }
    // Every read below fits in the length checked above.
    if (reader.read<std::uint32_t>().value_or(0) != magic) {
        return make_error(ErrorCode::Parse, "not a chunk: bad magic");
    }
    Header h;
    h.version = reader.read<std::uint16_t>().value_or(0);
    h.encoding = reader.read<std::uint8_t>().value_or(0);
    h.log2 = reader.read<std::uint8_t>().value_or(0);
    h.key_bits.hi = reader.read<std::uint64_t>().value_or(0);
    h.key_bits.lo = reader.read<std::uint64_t>().value_or(0);
    h.stamp.generator = reader.read<std::uint32_t>().value_or(0);
    h.stamp.edit_sequence = reader.read<std::uint64_t>().value_or(0);
    h.payload_size = reader.read<std::uint32_t>().value_or(0);
    h.crc = reader.read<std::uint32_t>().value_or(0);
    return h;
}

} // namespace

Result<ChunkCodec> ChunkCodec::create(int level) {
    auto compressor = zstd::Compressor::create(level);
    if (!compressor) {
        return std::unexpected{std::move(compressor.error())};
    }
    auto decompressor = zstd::Decompressor::create();
    if (!decompressor) {
        return std::unexpected{std::move(decompressor.error())};
    }
    return ChunkCodec{std::move(*compressor), std::move(*decompressor)};
}

Result<std::vector<std::byte>> ChunkCodec::encode(const Chunk& chunk) {
    const bool uniform = all_equal(chunk.samples);
    ByteWriter writer;
    writer.write(magic);
    writer.write(chunk_format_version);
    writer.write(static_cast<std::uint8_t>(uniform ? Encoding::Uniform : Encoding::Dense));
    writer.write(static_cast<std::uint8_t>(chunk_log2));
    writer.write(chunk.key.bits().hi);
    writer.write(chunk.key.bits().lo);
    writer.write(chunk.stamp.generator);
    writer.write(chunk.stamp.edit_sequence);

    std::vector<std::byte> payload;
    if (uniform) {
        ByteWriter sample;
        const Sample value = first_sample(chunk.samples);
        sample.write(value.distance);
        sample.write(value.material);
        payload = std::move(sample).take();
    } else {
        auto packed = compressor_.compress(to_planes(chunk.samples.dense()));
        if (!packed) {
            return std::unexpected{std::move(packed.error())};
        }
        payload = std::move(*packed);
    }
    // A compressed 128 KiB chunk is far below 4 GiB.
    writer.write(static_cast<std::uint32_t>(payload.size()));
    writer.write(std::uint32_t{0});
    writer.write_bytes(payload);

    const auto bytes = writer.view();
    writer.patch_u32(crc_offset,
                     crc32c(bytes.subspan(chunk_header_size), crc32c(bytes.first(crc_offset))));
    return std::move(writer).take();
}

Result<Chunk> ChunkCodec::decode(std::span<const std::byte> data) {
    ByteReader reader{data};
    auto header = read_header(reader);
    if (!header) {
        return std::unexpected{std::move(header.error())};
    }
    const Header& h = *header;
    if (h.version != chunk_format_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("chunk format version {}", h.version));
    }
    if (h.payload_size != reader.remaining()) {
        return make_error(ErrorCode::Corrupt,
                          std::format("chunk payload is {} bytes but {} follow the header",
                                      h.payload_size, reader.remaining()));
    }
    const auto payload = data.subspan(chunk_header_size);
    if (crc32c(payload, crc32c(data.first(crc_offset))) != h.crc) {
        return make_error(ErrorCode::Corrupt, "chunk checksum mismatch");
    }
    if (h.log2 != chunk_log2) {
        return make_error(
            ErrorCode::Unsupported,
            std::format("chunk of {}^3 samples", 1U << std::min<unsigned>(h.log2, 31)));
    }
    const auto key = spatial::CellKey::from_bits(h.key_bits);
    if (!key) {
        return make_error(ErrorCode::Corrupt, "chunk key is not a valid cell key");
    }

    Chunk chunk{.key = *key, .stamp = h.stamp, .samples = {}};
    switch (static_cast<Encoding>(h.encoding)) {
    case Encoding::Uniform: {
        if (payload.size() != uniform_payload_size) {
            return make_error(ErrorCode::Corrupt,
                              std::format("uniform chunk payload is {} bytes", payload.size()));
        }
        ByteReader sample{payload};
        const auto distance = sample.read<Distance>().value_or(0);
        const auto material = sample.read<MaterialId>().value_or(0);
        if (distance < distance_min) {
            return make_error(ErrorCode::Corrupt, std::format("uniform distance {}", distance));
        }
        chunk.samples = ChunkSamples::filled(Sample{.distance = distance, .material = material});
        return chunk;
    }
    case Encoding::Dense: {
        auto raw = decompressor_.decompress(payload, dense_raw_size);
        if (!raw) {
            return make_error(ErrorCode::Corrupt,
                              std::format("dense chunk payload: {}", raw.error().message));
        }
        auto samples = from_planes(*raw);
        if (!samples) {
            return std::unexpected{std::move(samples.error())};
        }
        chunk.samples = ChunkSamples::from_dense(std::move(*samples));
        return chunk;
    }
    }
    return make_error(ErrorCode::Unsupported, std::format("chunk encoding {}", h.encoding));
}

} // namespace ws::terrain
