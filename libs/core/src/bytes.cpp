#include <ws/core/bytes.hpp>

#include <ws/core/assert.hpp>

#include <array>
#include <format>

namespace ws {

void ByteWriter::write_bytes(std::span<const std::byte> data) {
    bytes_.insert(bytes_.end(), data.begin(), data.end());
}

void ByteWriter::patch_u32(std::size_t offset, std::uint32_t value) {
    const bool fits = offset <= bytes_.size() && bytes_.size() - offset >= sizeof(value);
    WS_ASSERT(fits, "patch past the end of the written bytes");
    for (std::size_t i = 0; i < sizeof(value); ++i) {
        bytes_[offset + i] = static_cast<std::byte>((value >> (8U * i)) & 0xFFU);
    }
}

Result<std::span<const std::byte>> ByteReader::read_bytes(std::size_t count) {
    if (count > remaining()) {
        return make_error(ErrorCode::Parse,
                          std::format("truncated: need {} bytes at offset {}, {} left", count,
                                      position_, remaining()));
    }
    auto taken = data_.subspan(position_, count);
    position_ += count;
    return taken;
}

namespace {

constexpr std::uint32_t crc32c_polynomial = 0x82F63B78U; // reflected 0x1EDC6F41

constexpr std::array<std::uint32_t, 256> make_crc32c_table() {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t i = 0; i < table.size(); ++i) {
        std::uint32_t crc = i;
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1U) != 0 ? (crc >> 1U) ^ crc32c_polynomial : crc >> 1U;
        }
        table[i] = crc;
    }
    return table;
}

constexpr auto crc32c_table = make_crc32c_table();

} // namespace

std::uint32_t crc32c(std::span<const std::byte> data, std::uint32_t seed) noexcept {
    std::uint32_t crc = ~seed;
    for (const std::byte b : data) {
        crc = crc32c_table[(crc ^ std::to_integer<std::uint32_t>(b)) & 0xFFU] ^ (crc >> 8U);
    }
    return ~crc;
}

} // namespace ws
