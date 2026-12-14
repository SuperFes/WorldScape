#include <ws/image/image.hpp>

#include <ws/core/assert.hpp>
#include <ws/core/bytes.hpp>

#include <algorithm>
#include <array>
#include <format>
#include <limits>
#include <string_view>

namespace ws::image {

namespace {

// Rows are limited so a row and its filter byte fit any index type comfortably.
constexpr std::uint32_t max_side = 1U << 15U;

constexpr std::array<std::uint32_t, 256> crc_table = [] {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t n = 0; n < table.size(); ++n) {
        std::uint32_t c = n;
        for (int k = 0; k < 8; ++k) {
            c = ((c & 1U) != 0U) ? 0xEDB88320U ^ (c >> 1U) : c >> 1U;
        }
        table.at(n) = c;
    }
    return table;
}();

// PNG integers are big-endian.
void write_be(ByteWriter& w, std::uint32_t v) {
    for (int shift = 24; shift >= 0; shift -= 8) {
        w.write(static_cast<std::uint8_t>((v >> static_cast<unsigned>(shift)) & 0xFFU));
    }
}

void write_chunk(ByteWriter& out, std::string_view type, std::span<const std::byte> data) {
    WS_ASSERT(type.size() == 4, "PNG chunk types have four letters");
    write_be(out, static_cast<std::uint32_t>(data.size()));
    ByteWriter body;
    for (const char c : type) {
        body.write(static_cast<std::uint8_t>(c));
    }
    body.write_bytes(data);
    out.write_bytes(body.view());
    write_be(out, crc32(body.view()));
}

// A zlib stream of stored deflate blocks.
std::vector<std::byte> zlib_stored(std::span<const std::byte> data) {
    constexpr std::size_t max_block = 65535;
    ByteWriter w;
    // CMF: deflate with a 32 KiB window; FLG makes CMF*256+FLG a multiple of 31, no dictionary.
    w.write(std::uint8_t{0x78});
    w.write(std::uint8_t{0x01});
    std::size_t at = 0;
    do {
        const std::size_t n = std::min(max_block, data.size() - at);
        const bool last = at + n == data.size();
        w.write(static_cast<std::uint8_t>(last ? 1U : 0U));
        const auto len = static_cast<std::uint16_t>(n);
        w.write(len);
        w.write(static_cast<std::uint16_t>(~len));
        w.write_bytes(data.subspan(at, n));
        at += n;
    } while (at < data.size());
    write_be(w, adler32(data));
    return std::move(w).take();
}

} // namespace

Image::Image(std::uint32_t width, std::uint32_t height, Rgb fill)
    : width_(width), height_(height),
      pixels_(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), fill) {}

Result<Image> Image::create(std::uint32_t width, std::uint32_t height, Rgb fill) {
    if (width == 0 || height == 0 || width > max_side || height > max_side) {
        return make_error(ErrorCode::InvalidArgument,
                          std::format("image size {}x{} is not between 1 and {} on each side",
                                      width, height, max_side));
    }
    return Image(width, height, fill);
}

Rgb& Image::at(std::uint32_t x, std::uint32_t y) {
    WS_ASSERT(contains(x, y), "pixel outside the image");
    return pixels_.at((static_cast<std::size_t>(y) * width_) + x);
}

const Rgb& Image::at(std::uint32_t x, std::uint32_t y) const {
    WS_ASSERT(contains(x, y), "pixel outside the image");
    return pixels_.at((static_cast<std::size_t>(y) * width_) + x);
}

std::vector<std::byte> encode_png(const Image& image) {
    ByteWriter out;
    constexpr std::array<std::uint8_t, 8> signature{0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A};
    for (const std::uint8_t b : signature) {
        out.write(b);
    }

    ByteWriter header;
    write_be(header, image.width());
    write_be(header, image.height());
    // 8-bit truecolour, deflate, adaptive filtering, no interlace.
    constexpr std::array<std::uint8_t, 5> format{8, 2, 0, 0, 0};
    for (const std::uint8_t b : format) {
        header.write(b);
    }
    write_chunk(out, "IHDR", header.view());

    // Every row starts with filter type 0 (none).
    ByteWriter raw;
    for (std::uint32_t y = 0; y < image.height(); ++y) {
        raw.write(std::uint8_t{0});
        for (std::uint32_t x = 0; x < image.width(); ++x) {
            const Rgb& p = image.at(x, y);
            raw.write(p.r);
            raw.write(p.g);
            raw.write(p.b);
        }
    }
    write_chunk(out, "IDAT", zlib_stored(raw.view()));
    write_chunk(out, "IEND", {});
    return std::move(out).take();
}

std::uint32_t crc32(std::span<const std::byte> data) noexcept {
    std::uint32_t c = 0xFFFFFFFFU;
    for (const std::byte b : data) {
        c = crc_table.at((c ^ std::to_integer<std::uint32_t>(b)) & 0xFFU) ^ (c >> 8U);
    }
    return c ^ 0xFFFFFFFFU;
}

std::uint32_t adler32(std::span<const std::byte> data) noexcept {
    constexpr std::uint32_t mod = 65521;
    std::uint32_t a = 1;
    std::uint32_t b = 0;
    for (const std::byte v : data) {
        a = (a + std::to_integer<std::uint32_t>(v)) % mod;
        b = (b + a) % mod;
    }
    return (b << 16U) | a;
}

} // namespace ws::image
