#include <ws/planet/fields_codec.hpp>

#include <ws/core/bytes.hpp>
#include <ws/geodesic/grid.hpp>

#include <bit>
#include <format>
#include <limits>

namespace ws::planet {

namespace {

constexpr std::uint32_t magic = 0x46505357U; // "WSPF" read little-endian
constexpr std::size_t crc_offset = 24;
// Three float fields of four planes each, crust type, two plate planes.
constexpr std::size_t planes_per_cell = (3 * 4) + 1 + 2;

std::size_t cells_for(std::uint32_t frequency) noexcept {
    const std::size_t f = frequency;
    return (10 * f * f) + 2;
}

// Appends `planes` byte planes of `values`, least significant byte first.
template <typename T>
void put_planes(std::span<std::byte> raw, std::size_t& plane, std::span<const T> values,
                std::size_t planes) {
    const std::size_t cells = values.size();
    for (std::size_t b = 0; b < planes; ++b, ++plane) {
        const auto out = raw.subspan(plane * cells, cells);
        for (std::size_t c = 0; c < cells; ++c) {
            out[c] = static_cast<std::byte>((values[c] >> (8U * b)) & 0xFFU);
        }
    }
}

template <typename T>
void get_planes(std::span<const std::byte> raw, std::size_t& plane, std::span<T> values,
                std::size_t planes) {
    const std::size_t cells = values.size();
    for (std::size_t b = 0; b < planes; ++b, ++plane) {
        const auto in = raw.subspan(plane * cells, cells);
        for (std::size_t c = 0; c < cells; ++c) {
            values[c] = static_cast<T>(
                values[c] | (static_cast<T>(std::to_integer<unsigned>(in[c])) << (8U * b)));
        }
    }
}

std::vector<std::uint32_t> float_bits(const std::vector<float>& values) {
    std::vector<std::uint32_t> bits(values.size());
    for (std::size_t i = 0; i < values.size(); ++i) {
        bits[i] = std::bit_cast<std::uint32_t>(values[i]);
    }
    return bits;
}

std::vector<float> from_bits(const std::vector<std::uint32_t>& bits) {
    std::vector<float> values(bits.size());
    for (std::size_t i = 0; i < bits.size(); ++i) {
        values[i] = std::bit_cast<float>(bits[i]);
    }
    return values;
}

std::vector<std::byte> to_planes(const PlanetFields& f) {
    const std::size_t cells = f.cell_count();
    std::vector<std::byte> raw(planes_per_cell * cells);
    std::size_t plane = 0;
    for (const std::vector<float>* field :
         {&f.elevation_km, &f.crust_thickness_km, &f.crust_age_myr}) {
        const std::vector<std::uint32_t> bits = float_bits(*field);
        put_planes<std::uint32_t>(raw, plane, bits, 4);
    }
    std::vector<std::uint8_t> types(cells);
    for (std::size_t c = 0; c < cells; ++c) {
        types[c] = static_cast<std::uint8_t>(f.crust_type[c]);
    }
    put_planes<std::uint8_t>(raw, plane, types, 1);
    put_planes<tectonics::PlateId>(raw, plane, f.plate, 2);
    return raw;
}

void from_planes(std::span<const std::byte> raw, PlanetFields& f, std::size_t cells) {
    std::size_t plane = 0;
    for (std::vector<float>* field : {&f.elevation_km, &f.crust_thickness_km, &f.crust_age_myr}) {
        std::vector<std::uint32_t> bits(cells, 0);
        get_planes<std::uint32_t>(raw, plane, bits, 4);
        *field = from_bits(bits);
    }
    std::vector<std::uint8_t> types(cells, 0);
    get_planes<std::uint8_t>(raw, plane, types, 1);
    f.crust_type.resize(cells);
    for (std::size_t c = 0; c < cells; ++c) {
        f.crust_type[c] = static_cast<tectonics::CrustType>(types[c]);
    }
    f.plate.assign(cells, 0);
    get_planes<tectonics::PlateId>(raw, plane, f.plate, 2);
}

struct Header {
    std::uint16_t version = 0;
    std::uint16_t reserved = 0;
    std::uint32_t frequency = 0;
    std::uint64_t source = 0;
    std::uint32_t payload_size = 0;
    std::uint32_t crc = 0;
};

// Reads the fixed header; the reader is left at the payload.
Result<Header> read_header(ByteReader& reader) {
    if (reader.remaining() < fields_header_size) {
        return make_error(ErrorCode::Parse, std::format("{} bytes is too short for planet fields",
                                                        reader.remaining()));
    }
    // Every read below fits in the length checked above.
    if (reader.read<std::uint32_t>().value_or(0) != magic) {
        return make_error(ErrorCode::Parse, "not planet fields: bad magic");
    }
    Header h;
    h.version = reader.read<std::uint16_t>().value_or(0);
    h.reserved = reader.read<std::uint16_t>().value_or(0);
    h.frequency = reader.read<std::uint32_t>().value_or(0);
    h.source = reader.read<std::uint64_t>().value_or(0);
    h.payload_size = reader.read<std::uint32_t>().value_or(0);
    h.crc = reader.read<std::uint32_t>().value_or(0);
    return h;
}

} // namespace

Result<FieldsCodec> FieldsCodec::create(int level) {
    auto compressor = zstd::Compressor::create(level);
    if (!compressor) {
        return std::unexpected{std::move(compressor.error())};
    }
    auto decompressor = zstd::Decompressor::create();
    if (!decompressor) {
        return std::unexpected{std::move(decompressor.error())};
    }
    return FieldsCodec{std::move(*compressor), std::move(*decompressor)};
}

Result<std::vector<std::byte>> FieldsCodec::encode(const PlanetFields& fields) {
    if (auto valid = validate(fields); !valid) {
        return std::unexpected{std::move(valid.error())};
    }
    auto payload = compressor_.compress(to_planes(fields));
    if (!payload) {
        return std::unexpected{std::move(payload.error())};
    }
    if (payload->size() > std::numeric_limits<std::uint32_t>::max()) {
        return make_error(ErrorCode::Overflow, "planet fields payload exceeds 4 GiB");
    }
    ByteWriter writer;
    writer.write(magic);
    writer.write(fields_format_version);
    writer.write(std::uint16_t{0});
    writer.write(static_cast<std::uint32_t>(fields.grid_frequency));
    writer.write(fields.source);
    writer.write(static_cast<std::uint32_t>(payload->size()));
    writer.write(std::uint32_t{0});
    writer.write_bytes(*payload);

    const auto bytes = writer.view();
    writer.patch_u32(crc_offset,
                     crc32c(bytes.subspan(fields_header_size), crc32c(bytes.first(crc_offset))));
    return std::move(writer).take();
}

Result<PlanetFields> FieldsCodec::decode(std::span<const std::byte> data) {
    ByteReader reader{data};
    auto header = read_header(reader);
    if (!header) {
        return std::unexpected{std::move(header.error())};
    }
    const Header& h = *header;
    if (h.version != fields_format_version) {
        return make_error(ErrorCode::Unsupported,
                          std::format("planet fields format version {}", h.version));
    }
    if (h.payload_size != reader.remaining()) {
        return make_error(ErrorCode::Corrupt,
                          std::format("planet fields payload is {} bytes but {} follow the header",
                                      h.payload_size, reader.remaining()));
    }
    const auto payload = data.subspan(fields_header_size);
    if (crc32c(payload, crc32c(data.first(crc_offset))) != h.crc) {
        return make_error(ErrorCode::Corrupt, "planet fields checksum mismatch");
    }
    if (h.reserved != 0 || h.frequency < 1 ||
        h.frequency > static_cast<std::uint32_t>(geodesic::Grid::max_frequency)) {
        return make_error(ErrorCode::Corrupt,
                          std::format("planet fields header: frequency {}, reserved {}",
                                      h.frequency, h.reserved));
    }
    const std::size_t cells = cells_for(h.frequency);
    auto raw = decompressor_.decompress(payload, planes_per_cell * cells);
    if (!raw) {
        return make_error(ErrorCode::Corrupt,
                          std::format("planet fields payload: {}", raw.error().message));
    }
    PlanetFields fields;
    fields.grid_frequency = static_cast<int>(h.frequency);
    fields.source = h.source;
    from_planes(*raw, fields, cells);
    if (auto valid = validate(fields); !valid) {
        return make_error(ErrorCode::Corrupt, valid.error().message);
    }
    return fields;
}

} // namespace ws::planet
