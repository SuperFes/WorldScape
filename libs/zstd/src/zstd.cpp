#include <ws/zstd/zstd.hpp>

#include <zstd.h>

#include <format>
#include <string>

namespace ws::zstd {

namespace {

bool failed(std::size_t code) noexcept {
    return ZSTD_isError(code) != 0;
}

std::string reason(std::size_t code) {
    return ZSTD_getErrorName(code);
}

} // namespace

void Compressor::Free::operator()(ZSTD_CCtx_s* context) const noexcept {
    ZSTD_freeCCtx(context);
}

void Decompressor::Free::operator()(ZSTD_DCtx_s* context) const noexcept {
    ZSTD_freeDCtx(context);
}

Result<Compressor> Compressor::create(int level) {
    if (level < ZSTD_minCLevel() || level > ZSTD_maxCLevel()) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("zstd level {} outside [{}, {}]", level, ZSTD_minCLevel(),
                                      ZSTD_maxCLevel()));
    }
    std::unique_ptr<ZSTD_CCtx_s, Free> context{ZSTD_createCCtx()};
    if (!context) {
        return make_error(ErrorCode::InitFailed, "zstd could not allocate a compression context");
    }
    for (const auto& [parameter, value] :
         {std::pair{ZSTD_c_compressionLevel, level}, std::pair{ZSTD_c_checksumFlag, 1},
          std::pair{ZSTD_c_contentSizeFlag, 1}}) {
        const std::size_t code = ZSTD_CCtx_setParameter(context.get(), parameter, value);
        if (failed(code)) {
            return make_error(
                ErrorCode::InitFailed,
                std::format("zstd rejected a compression parameter: {}", reason(code)));
        }
    }
    return Compressor{std::move(context), level};
}

Result<std::vector<std::byte>> Compressor::compress(std::span<const std::byte> input) {
    const std::size_t bound = ZSTD_compressBound(input.size());
    if (failed(bound)) {
        return make_error(ErrorCode::OutOfRange,
                          std::format("{} bytes is too large for zstd", input.size()));
    }
    std::vector<std::byte> output(bound);
    const std::size_t written =
        ZSTD_compress2(context_.get(), output.data(), output.size(), input.data(), input.size());
    if (failed(written)) {
        return make_error(ErrorCode::Unknown,
                          std::format("zstd compression failed: {}", reason(written)));
    }
    output.resize(written);
    output.shrink_to_fit();
    return output;
}

Result<Decompressor> Decompressor::create() {
    std::unique_ptr<ZSTD_DCtx_s, Free> context{ZSTD_createDCtx()};
    if (!context) {
        return make_error(ErrorCode::InitFailed, "zstd could not allocate a decompression context");
    }
    return Decompressor{std::move(context)};
}

Result<std::vector<std::byte>> Decompressor::decompress(std::span<const std::byte> input,
                                                        std::size_t expected_size) {
    const std::size_t frame_size = ZSTD_findFrameCompressedSize(input.data(), input.size());
    if (failed(frame_size)) {
        return make_error(ErrorCode::Parse,
                          std::format("not a zstd frame: {}", reason(frame_size)));
    }
    if (frame_size != input.size()) {
        return make_error(
            ErrorCode::Parse,
            std::format("zstd frame is {} bytes but the input is {}", frame_size, input.size()));
    }
    const unsigned long long declared = ZSTD_getFrameContentSize(input.data(), input.size());
    if (declared == ZSTD_CONTENTSIZE_UNKNOWN || declared == ZSTD_CONTENTSIZE_ERROR) {
        return make_error(ErrorCode::Parse, "zstd frame does not declare its content size");
    }
    if (declared != expected_size) {
        return make_error(ErrorCode::Parse, std::format("zstd frame declares {} bytes, expected {}",
                                                        declared, expected_size));
    }
    std::vector<std::byte> output(expected_size);
    const std::size_t written = ZSTD_decompressDCtx(context_.get(), output.data(), output.size(),
                                                    input.data(), input.size());
    if (failed(written)) {
        return make_error(ErrorCode::Parse,
                          std::format("zstd decompression failed: {}", reason(written)));
    }
    if (written != expected_size) {
        return make_error(ErrorCode::Parse, std::format("zstd produced {} bytes, expected {}",
                                                        written, expected_size));
    }
    return output;
}

} // namespace ws::zstd
