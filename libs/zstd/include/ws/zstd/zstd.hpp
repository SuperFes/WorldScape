#pragma once

#include <ws/core/result.hpp>

#include <cstddef>
#include <memory>
#include <span>
#include <vector>

struct ZSTD_CCtx_s;
struct ZSTD_DCtx_s;

namespace ws::zstd {

inline constexpr int default_level = 3;

// Each holds a reusable zstd context: create one per thread, not one per call.
class Compressor {
public:
    // Fails for levels outside what the linked zstd supports.
    [[nodiscard]] static Result<Compressor> create(int level = default_level);

    // Produces one frame that records its content size and a checksum of the content.
    [[nodiscard]] Result<std::vector<std::byte>> compress(std::span<const std::byte> input);

    [[nodiscard]] int level() const noexcept { return level_; }

private:
    struct Free {
        void operator()(ZSTD_CCtx_s* context) const noexcept;
    };
    Compressor(std::unique_ptr<ZSTD_CCtx_s, Free> context, int level) noexcept
        : context_{std::move(context)}, level_{level} {}

    std::unique_ptr<ZSTD_CCtx_s, Free> context_;
    int level_;
};

class Decompressor {
public:
    [[nodiscard]] static Result<Decompressor> create();

    // Safe on untrusted input: it must be exactly one frame declaring `expected_size` bytes of
    // content, so a damaged or hostile header cannot make it allocate more than the caller expects.
    [[nodiscard]] Result<std::vector<std::byte>> decompress(std::span<const std::byte> input,
                                                            std::size_t expected_size);

private:
    struct Free {
        void operator()(ZSTD_DCtx_s* context) const noexcept;
    };
    explicit Decompressor(std::unique_ptr<ZSTD_DCtx_s, Free> context) noexcept
        : context_{std::move(context)} {}

    std::unique_ptr<ZSTD_DCtx_s, Free> context_;
};

} // namespace ws::zstd
