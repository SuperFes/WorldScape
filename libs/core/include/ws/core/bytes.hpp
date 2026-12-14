#pragma once

#include <ws/core/result.hpp>

#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <utility>
#include <vector>

namespace ws {

// Little-endian binary encoding for anything that leaves the process (files, databases, network).
// Byte order is explicit, so the encoded form is the same on every platform.

class ByteWriter {
public:
    template <std::integral T>
    void write(T value) {
        auto bits = static_cast<std::make_unsigned_t<T>>(value);
        for (std::size_t i = 0; i < sizeof(T); ++i) {
            bytes_.push_back(static_cast<std::byte>(bits & 0xFFU));
            if constexpr (sizeof(T) > 1) {
                bits = static_cast<std::make_unsigned_t<T>>(bits >> 8U);
            }
        }
    }

    void write_bytes(std::span<const std::byte> data);

    // Overwrites a value written earlier, for fields known only after what follows them.
    void patch_u32(std::size_t offset, std::uint32_t value);

    [[nodiscard]] std::size_t size() const noexcept { return bytes_.size(); }
    [[nodiscard]] std::span<const std::byte> view() const noexcept { return bytes_; }
    [[nodiscard]] std::vector<std::byte> take() && noexcept { return std::move(bytes_); }

private:
    std::vector<std::byte> bytes_;
};

// Reads from a buffer it does not own; spans it returns point into that buffer. Every read is
// bounds-checked and a short buffer is a Parse error, so it is safe on untrusted input.
class ByteReader {
public:
    explicit ByteReader(std::span<const std::byte> data) noexcept : data_{data} {}

    template <std::integral T>
    [[nodiscard]] Result<T> read() {
        auto taken = read_bytes(sizeof(T));
        if (!taken) {
            return std::unexpected{std::move(taken.error())};
        }
        std::make_unsigned_t<T> bits = 0;
        for (std::size_t i = sizeof(T); i-- > 0;) {
            if constexpr (sizeof(T) > 1) {
                bits = static_cast<std::make_unsigned_t<T>>(bits << 8U);
            }
            bits = static_cast<std::make_unsigned_t<T>>(bits |
                                                        std::to_integer<std::uint8_t>((*taken)[i]));
        }
        return static_cast<T>(bits);
    }

    [[nodiscard]] Result<std::span<const std::byte>> read_bytes(std::size_t count);

    [[nodiscard]] std::size_t position() const noexcept { return position_; }
    [[nodiscard]] std::size_t remaining() const noexcept { return data_.size() - position_; }
    [[nodiscard]] bool at_end() const noexcept { return position_ == data_.size(); }

private:
    std::span<const std::byte> data_;
    std::size_t position_ = 0;
};

// CRC-32C (Castagnoli), the checksum used by iSCSI, ext4 and SSE4.2's crc32 instruction.
// Pass a previous result as `seed` to continue over a further buffer.
[[nodiscard]] std::uint32_t crc32c(std::span<const std::byte> data,
                                   std::uint32_t seed = 0) noexcept;

} // namespace ws
