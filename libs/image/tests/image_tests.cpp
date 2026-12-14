#include <ws/image/image.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

using namespace ws::image;
using ws::testing::unwrap;

namespace {

std::vector<std::byte> bytes_of(std::string_view text) {
    std::vector<std::byte> out;
    out.reserve(text.size());
    for (const char c : text) {
        out.push_back(static_cast<std::byte>(c));
    }
    return out;
}

std::uint32_t be32(const std::vector<std::byte>& d, std::size_t at) {
    std::uint32_t v = 0;
    for (std::size_t i = 0; i < 4; ++i) {
        v = (v << 8U) | std::to_integer<std::uint32_t>(d.at(at + i));
    }
    return v;
}

std::uint32_t le16(const std::vector<std::byte>& d, std::size_t at) {
    return std::to_integer<std::uint32_t>(d.at(at)) |
           (std::to_integer<std::uint32_t>(d.at(at + 1)) << 8U);
}

struct Chunk {
    std::string type;
    std::vector<std::byte> data;
};

// Splits a PNG into its chunks, checking the signature and every chunk's CRC.
std::vector<Chunk> chunks_of(const std::vector<std::byte>& png) {
    const std::vector<std::byte> signature{std::byte{0x89}, std::byte{'P'},  std::byte{'N'},
                                           std::byte{'G'},  std::byte{0x0D}, std::byte{0x0A},
                                           std::byte{0x1A}, std::byte{0x0A}};
    REQUIRE(std::vector<std::byte>(png.begin(), png.begin() + 8) == signature);
    std::vector<Chunk> chunks;
    std::size_t at = 8;
    while (at < png.size()) {
        const std::uint32_t length = be32(png, at);
        const auto begin = png.begin() + static_cast<std::ptrdiff_t>(at + 4);
        const std::vector<std::byte> typed(begin, begin + 4 + length);
        REQUIRE(crc32(typed) == be32(png, at + 8 + length));
        Chunk c;
        for (std::size_t i = 0; i < 4; ++i) {
            c.type += static_cast<char>(typed.at(i));
        }
        c.data.assign(typed.begin() + 4, typed.end());
        chunks.push_back(std::move(c));
        at += 12 + length;
    }
    REQUIRE(at == png.size());
    return chunks;
}

// Reads a zlib stream made only of stored blocks, checking its framing and Adler-32.
std::vector<std::byte> unstore(const std::vector<std::byte>& z) {
    REQUIRE(((std::to_integer<unsigned>(z.at(0)) << 8U) | std::to_integer<unsigned>(z.at(1))) %
                31U ==
            0U);
    std::vector<std::byte> out;
    std::size_t at = 2;
    bool last = false;
    while (!last) {
        const auto header = std::to_integer<unsigned>(z.at(at));
        REQUIRE((header >> 1U) == 0U);
        last = (header & 1U) != 0U;
        const std::uint32_t len = le16(z, at + 1);
        REQUIRE((len ^ le16(z, at + 3)) == 0xFFFFU);
        const auto begin = z.begin() + static_cast<std::ptrdiff_t>(at + 5);
        out.insert(out.end(), begin, begin + len);
        at += 5 + len;
    }
    REQUIRE(be32(z, at) == adler32(out));
    REQUIRE(at + 4 == z.size());
    return out;
}

} // namespace

TEST_CASE("checksums match their published check values", "[image]") {
    CHECK(crc32(bytes_of("123456789")) == 0xCBF43926U);
    CHECK(crc32({}) == 0U);
    CHECK(adler32(bytes_of("Wikipedia")) == 0x11E60398U);
    CHECK(adler32({}) == 1U);
}

TEST_CASE("images refuse sizes they cannot hold", "[image]") {
    CHECK_FALSE(Image::create(0, 4));
    CHECK_FALSE(Image::create(4, 0));
    CHECK_FALSE(Image::create(40000, 1));
    const Image image = unwrap(Image::create(3, 2, Rgb{.r = 1, .g = 2, .b = 3}));
    CHECK(image.pixels().size() == 6);
    CHECK(image.at(2, 1) == Rgb{.r = 1, .g = 2, .b = 3});
}

TEST_CASE("PNG files hold the image row by row", "[image]") {
    // Wide enough that the image data spans several stored blocks.
    Image image = unwrap(Image::create(200, 130));
    for (std::uint32_t y = 0; y < image.height(); ++y) {
        for (std::uint32_t x = 0; x < image.width(); ++x) {
            image.at(x, y) = Rgb{.r = static_cast<std::uint8_t>(x),
                                 .g = static_cast<std::uint8_t>(y),
                                 .b = static_cast<std::uint8_t>(x ^ y)};
        }
    }
    const auto chunks = chunks_of(encode_png(image));
    REQUIRE(chunks.size() == 3);
    CHECK(chunks[0].type == "IHDR");
    CHECK(chunks[1].type == "IDAT");
    CHECK(chunks[2].type == "IEND");
    CHECK(chunks[2].data.empty());

    const auto& ihdr = chunks[0].data;
    REQUIRE(ihdr.size() == 13);
    CHECK(be32(ihdr, 0) == 200);
    CHECK(be32(ihdr, 4) == 130);
    CHECK(ihdr[8] == std::byte{8});
    CHECK(ihdr[9] == std::byte{2});

    const auto raw = unstore(chunks[1].data);
    const std::size_t stride = 1 + (3 * 200);
    REQUIRE(raw.size() == stride * 130);
    REQUIRE(raw.size() > 65535);
    for (std::uint32_t y = 0; y < 130; ++y) {
        REQUIRE(raw.at(y * stride) == std::byte{0});
        for (std::uint32_t x = 0; x < 200; ++x) {
            const std::size_t at = (y * stride) + 1 + (std::size_t{3} * x);
            REQUIRE(raw.at(at) == std::byte{static_cast<std::uint8_t>(x)});
            REQUIRE(raw.at(at + 1) == std::byte{static_cast<std::uint8_t>(y)});
            REQUIRE(raw.at(at + 2) == std::byte{static_cast<std::uint8_t>(x ^ y)});
        }
    }
}
