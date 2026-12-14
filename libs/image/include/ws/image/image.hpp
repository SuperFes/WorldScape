#pragma once

#include <ws/core/result.hpp>

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

namespace ws::image {

struct Rgb {
    std::uint8_t r = 0;
    std::uint8_t g = 0;
    std::uint8_t b = 0;

    friend bool operator==(const Rgb&, const Rgb&) = default;
};

// An 8-bit RGB raster, rows top to bottom.
class Image {
public:
    // InvalidArgument for an empty size or one too large to address.
    [[nodiscard]] static Result<Image> create(std::uint32_t width, std::uint32_t height,
                                              Rgb fill = {});

    [[nodiscard]] std::uint32_t width() const noexcept { return width_; }
    [[nodiscard]] std::uint32_t height() const noexcept { return height_; }
    [[nodiscard]] bool contains(std::uint32_t x, std::uint32_t y) const noexcept {
        return x < width_ && y < height_;
    }
    [[nodiscard]] Rgb& at(std::uint32_t x, std::uint32_t y);
    [[nodiscard]] const Rgb& at(std::uint32_t x, std::uint32_t y) const;
    [[nodiscard]] std::span<const Rgb> pixels() const noexcept { return pixels_; }

private:
    Image(std::uint32_t width, std::uint32_t height, Rgb fill);

    std::uint32_t width_ = 0;
    std::uint32_t height_ = 0;
    std::vector<Rgb> pixels_;
};

// A PNG file. The image data is stored uncompressed, which every reader accepts.
[[nodiscard]] std::vector<std::byte> encode_png(const Image& image);

// The checksums PNG uses: CRC-32 (ISO 3309) over chunks and Adler-32 over the zlib stream.
[[nodiscard]] std::uint32_t crc32(std::span<const std::byte> data) noexcept;
[[nodiscard]] std::uint32_t adler32(std::span<const std::byte> data) noexcept;

} // namespace ws::image
