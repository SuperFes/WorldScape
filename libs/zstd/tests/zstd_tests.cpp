#include <ws/zstd/zstd.hpp>

#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <random>
#include <vector>

namespace {

std::vector<std::byte> sample_data(std::size_t count) {
    std::vector<std::byte> data;
    data.reserve(count);
    std::mt19937 rng{1234};
    for (std::size_t i = 0; i < count; ++i) {
        // Long runs with occasional noise, compressible the way terrain samples are.
        data.push_back(static_cast<std::byte>((i / 64) + (rng() % 16 == 0 ? 1U : 0U)));
    }
    return data;
}

ws::zstd::Compressor compressor() {
    return ws::testing::unwrap(ws::zstd::Compressor::create());
}

ws::zstd::Decompressor decompressor() {
    return ws::testing::unwrap(ws::zstd::Decompressor::create());
}

} // namespace

TEST_CASE("zstd round-trips data", "[zstd]") {
    auto packer = compressor();
    auto unpacker = decompressor();
    for (const std::size_t size :
         {std::size_t{0}, std::size_t{1}, std::size_t{4096}, std::size_t{131072}}) {
        const auto original = sample_data(size);
        const auto packed = ws::testing::unwrap(packer.compress(original));
        CHECK(ws::testing::unwrap(unpacker.decompress(packed, size)) == original);
    }
}

TEST_CASE("zstd compresses repetitive data", "[zstd]") {
    auto packer = compressor();
    const auto original = sample_data(131072);
    CHECK(ws::testing::unwrap(packer.compress(original)).size() < original.size() / 4);
}

TEST_CASE("zstd rejects levels it does not support", "[zstd]") {
    CHECK_FALSE(ws::zstd::Compressor::create(1000));
    CHECK(ws::zstd::Compressor::create(1));
    CHECK(ws::zstd::Compressor::create(19));
}

TEST_CASE("zstd decompression refuses bad input", "[zstd]") {
    auto packer = compressor();
    auto unpacker = decompressor();
    const auto original = sample_data(4096);
    const auto packed = ws::testing::unwrap(packer.compress(original));

    SECTION("wrong expected size") {
        auto result = unpacker.decompress(packed, original.size() + 1);
        REQUIRE_FALSE(result);
        CHECK(result.error().code == ws::ErrorCode::Parse);
        CHECK_FALSE(unpacker.decompress(packed, original.size() - 1));
    }
    SECTION("truncated frame") {
        CHECK_FALSE(
            unpacker.decompress(std::span{packed}.first(packed.size() - 1), original.size()));
    }
    SECTION("trailing bytes") {
        auto padded = packed;
        padded.push_back(std::byte{0});
        CHECK_FALSE(unpacker.decompress(padded, original.size()));
    }
    SECTION("not zstd") {
        CHECK_FALSE(unpacker.decompress(original, original.size()));
        CHECK_FALSE(unpacker.decompress({}, 0));
    }
    SECTION("every single-byte corruption is caught or harmless") {
        // The frame checksum covers the content, so a flipped bit never yields different data.
        for (std::size_t i = 0; i < packed.size(); ++i) {
            auto damaged = packed;
            damaged.at(i) ^= std::byte{0x10};
            auto result = unpacker.decompress(damaged, original.size());
            if (result) {
                CHECK(*result == original);
            }
        }
    }
    SECTION("context stays usable after a failure") {
        CHECK_FALSE(unpacker.decompress(original, original.size()));
        CHECK(ws::testing::unwrap(unpacker.decompress(packed, original.size())) == original);
    }
}
