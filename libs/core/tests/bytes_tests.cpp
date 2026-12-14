#include <ws/core/bytes.hpp>

#include <catch2/catch_test_macros.hpp>

#include <array>
#include <cstdint>
#include <limits>
#include <string_view>
#include <vector>

namespace {

std::vector<std::byte> bytes_of(std::string_view text) {
    std::vector<std::byte> out;
    out.reserve(text.size());
    for (const char c : text) {
        out.push_back(static_cast<std::byte>(c));
    }
    return out;
}

std::vector<std::byte> filled(std::size_t count, std::uint8_t value) {
    return std::vector<std::byte>(count, static_cast<std::byte>(value));
}

} // namespace

TEST_CASE("ByteWriter encodes little-endian", "[core][bytes]") {
    ws::ByteWriter writer;
    writer.write(std::uint8_t{0xAB});
    writer.write(std::uint16_t{0x1234});
    writer.write(std::uint32_t{0x89ABCDEF});
    writer.write(std::int16_t{-2});
    const std::array<std::uint8_t, 9> expected{0xAB, 0x34, 0x12, 0xEF, 0xCD,
                                               0xAB, 0x89, 0xFE, 0xFF};

    REQUIRE(writer.size() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        CHECK(std::to_integer<std::uint8_t>(writer.view()[i]) == expected.at(i));
    }
}

TEST_CASE("ByteReader round-trips every integer width", "[core][bytes]") {
    ws::ByteWriter writer;
    writer.write(std::numeric_limits<std::uint64_t>::max() - 5);
    writer.write(std::numeric_limits<std::int64_t>::min());
    writer.write(std::int32_t{-123456});
    writer.write(std::uint16_t{0xBEEF});
    writer.write_bytes(bytes_of("tail"));

    ws::ByteReader reader{writer.view()};
    CHECK(reader.read<std::uint64_t>() == std::numeric_limits<std::uint64_t>::max() - 5);
    CHECK(reader.read<std::int64_t>() == std::numeric_limits<std::int64_t>::min());
    CHECK(reader.read<std::int32_t>() == -123456);
    CHECK(reader.read<std::uint16_t>() == 0xBEEF);
    auto tail = reader.read_bytes(4);
    REQUIRE(tail);
    CHECK(std::to_integer<char>(tail->front()) == 't');
    CHECK(reader.at_end());
}

TEST_CASE("ByteReader refuses to read past the end", "[core][bytes]") {
    const auto data = filled(3, 0x7F);
    ws::ByteReader reader{data};

    auto value = reader.read<std::uint32_t>();
    REQUIRE_FALSE(value);
    CHECK(value.error().code == ws::ErrorCode::Parse);
    CHECK(reader.position() == 0);

    CHECK(reader.read<std::uint16_t>() == 0x7F7F);
    CHECK_FALSE(reader.read_bytes(2));
    CHECK(reader.remaining() == 1);
}

TEST_CASE("ByteWriter patches a placeholder", "[core][bytes]") {
    ws::ByteWriter writer;
    writer.write(std::uint8_t{1});
    const auto at = writer.size();
    writer.write(std::uint32_t{0});
    writer.write(std::uint8_t{2});
    writer.patch_u32(at, 0xDEADBEEF);

    ws::ByteReader reader{writer.view()};
    CHECK(reader.read<std::uint8_t>() == 1);
    CHECK(reader.read<std::uint32_t>() == 0xDEADBEEF);
    CHECK(reader.read<std::uint8_t>() == 2);
}

// Vectors from RFC 3720 appendix B.4 and the common "123456789" check value.
TEST_CASE("crc32c matches published check values", "[core][bytes][crc]") {
    CHECK(ws::crc32c(bytes_of("123456789")) == 0xE3069283U);
    CHECK(ws::crc32c(filled(32, 0x00)) == 0x8A9136AAU);
    CHECK(ws::crc32c(filled(32, 0xFF)) == 0x62A8AB43U);

    std::vector<std::byte> ascending;
    ascending.reserve(32);
    for (std::uint8_t i = 0; i < 32; ++i) {
        ascending.push_back(static_cast<std::byte>(i));
    }
    CHECK(ws::crc32c(ascending) == 0x46DD794EU);
    CHECK(ws::crc32c({}) == 0);
}

TEST_CASE("crc32c can continue across buffers", "[core][bytes][crc]") {
    const auto whole = bytes_of("hello, planet");
    const auto head = std::span{whole}.first(5);
    const auto rest = std::span{whole}.subspan(5);
    CHECK(ws::crc32c(rest, ws::crc32c(head)) == ws::crc32c(whole));
}
