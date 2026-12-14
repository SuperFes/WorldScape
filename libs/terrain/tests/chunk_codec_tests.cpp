#include <ws/terrain/chunk_codec.hpp>

#include <ws/core/bytes.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <cstdint>
#include <random>
#include <vector>

using ws::terrain::Chunk;
using ws::terrain::chunk_edge;
using ws::terrain::chunk_header_size;
using ws::terrain::chunk_volume;
using ws::terrain::ChunkSamples;
using ws::terrain::Sample;
using ws::testing::unwrap;

namespace {

ws::terrain::ChunkCodec codec() {
    return unwrap(ws::terrain::ChunkCodec::create());
}

ws::spatial::CellKey some_key() {
    return unwrap(ws::spatial::CellKey::from_coord({.depth = 12, .x = 1234, .y = 77, .z = 4000}));
}

// A tilted ground plane: rock below, air above, the shape most surface chunks have.
ChunkSamples ground() {
    std::vector<Sample> samples(chunk_volume);
    for (unsigned z = 0; z < chunk_edge; ++z) {
        for (unsigned y = 0; y < chunk_edge; ++y) {
            for (unsigned x = 0; x < chunk_edge; ++x) {
                const double height = 16.0 + (0.3 * x) - (0.2 * y);
                const double distance = (z - height) / std::sqrt(1.0 + 0.09 + 0.04);
                samples[ChunkSamples::index(x, y, z)] =
                    Sample{.distance = ws::terrain::quantize_distance(distance),
                           .material = distance < 0 ? ws::terrain::MaterialId{3}
                                                    : ws::terrain::material_none};
            }
        }
    }
    return ChunkSamples::from_dense(std::move(samples));
}

ChunkSamples noise() {
    std::vector<Sample> samples(chunk_volume);
    std::mt19937 rng{99};
    for (auto& s : samples) {
        s = Sample{.distance =
                       static_cast<ws::terrain::Distance>(static_cast<int>(rng() % 65535) - 32767),
                   .material = static_cast<ws::terrain::MaterialId>(rng())};
    }
    return ChunkSamples::from_dense(std::move(samples));
}

Chunk make_chunk(ChunkSamples samples) {
    return Chunk{.key = some_key(),
                 .stamp = {.generator = 0xA1B2C3D4U, .edit_sequence = 0x0102030405060708ULL},
                 .samples = std::move(samples)};
}

// Rewrites the checksum so a deliberately altered header reaches the checks after it.
void reseal(std::vector<std::byte>& bytes) {
    const auto view = std::span{bytes};
    const std::uint32_t crc =
        ws::crc32c(view.subspan(chunk_header_size), ws::crc32c(view.first(40)));
    for (std::size_t i = 0; i < 4; ++i) {
        bytes.at(40 + i) = static_cast<std::byte>((crc >> (8U * i)) & 0xFFU);
    }
}

} // namespace

TEST_CASE("chunk codec round-trips uniform and dense chunks", "[terrain][codec]") {
    auto c = codec();
    for (const auto& samples :
         {ChunkSamples{}, ChunkSamples::filled({.distance = -100, .material = 9}), ground(),
          noise()}) {
        const Chunk original = make_chunk(samples);
        const auto bytes = unwrap(c.encode(original));
        const Chunk decoded = unwrap(c.decode(bytes));
        CHECK(decoded == original);
        CHECK(decoded.key == original.key);
        CHECK(decoded.stamp == original.stamp);
    }
}

TEST_CASE("chunk codec writes the documented header", "[terrain][codec]") {
    auto c = codec();
    const auto bytes = unwrap(c.encode(make_chunk(ChunkSamples{})));
    REQUIRE(bytes.size() == chunk_header_size + 4);
    ws::ByteReader r{bytes};
    CHECK(r.read<std::uint32_t>() == 0x4B435357U);
    CHECK(std::to_integer<char>(bytes.at(0)) == 'W');
    CHECK(r.read<std::uint16_t>() == ws::terrain::chunk_format_version);
    CHECK(r.read<std::uint8_t>() == 0);
    CHECK(r.read<std::uint8_t>() == ws::terrain::chunk_log2);
    CHECK(r.read<std::uint64_t>() == some_key().bits().hi);
    CHECK(r.read<std::uint64_t>() == some_key().bits().lo);
    CHECK(r.read<std::uint32_t>() == 0xA1B2C3D4U);
    CHECK(r.read<std::uint64_t>() == 0x0102030405060708ULL);
    CHECK(r.read<std::uint32_t>() == 4);
}

TEST_CASE("chunk codec writes equal dense samples as uniform", "[terrain][codec]") {
    auto c = codec();
    const Sample rock{.distance = -32767, .material = 2};
    const auto dense = ChunkSamples::from_dense(std::vector<Sample>(chunk_volume, rock));
    const auto bytes = unwrap(c.encode(make_chunk(dense)));
    CHECK(bytes.size() == chunk_header_size + 4);
    const auto decoded = unwrap(c.decode(bytes));
    CHECK(decoded.samples.is_uniform());
    CHECK(decoded.samples.uniform_value() == rock);
}

TEST_CASE("chunk codec compresses a surface chunk well", "[terrain][codec]") {
    auto c = codec();
    const auto bytes = unwrap(c.encode(make_chunk(ground())));
    // 128 KiB of samples; a smooth surface should need a small fraction of that.
    CHECK(bytes.size() < chunk_volume * 4 / 16);
}

TEST_CASE("chunk codec rejects every truncation", "[terrain][codec]") {
    auto c = codec();
    const auto bytes = unwrap(c.encode(make_chunk(ground())));
    for (std::size_t length = 0; length < bytes.size(); ++length) {
        CHECK_FALSE(c.decode(std::span{bytes}.first(length)));
    }
}

TEST_CASE("chunk codec catches every single-byte corruption", "[terrain][codec]") {
    auto c = codec();
    for (const auto& samples : {ChunkSamples::filled({.distance = 5, .material = 1}), ground()}) {
        const auto bytes = unwrap(c.encode(make_chunk(samples)));
        for (std::size_t i = 0; i < bytes.size(); ++i) {
            auto damaged = bytes;
            damaged.at(i) ^= std::byte{0x01};
            CHECK_FALSE(c.decode(damaged));
        }
    }
}

TEST_CASE("chunk codec classifies what it refuses", "[terrain][codec]") {
    auto c = codec();
    const auto good = unwrap(c.encode(make_chunk(ChunkSamples{})));
    auto code_of = [&c](const std::vector<std::byte>& bytes) {
        auto result = c.decode(bytes);
        REQUIRE_FALSE(result);
        return result.error().code;
    };

    SECTION("not a chunk") {
        auto bytes = good;
        bytes.at(0) = std::byte{'X'};
        CHECK(code_of(bytes) == ws::ErrorCode::Parse);
    }
    SECTION("newer format") {
        auto bytes = good;
        bytes.at(4) = std::byte{2};
        CHECK(code_of(bytes) == ws::ErrorCode::Unsupported);
    }
    SECTION("damaged payload") {
        auto bytes = good;
        bytes.back() ^= std::byte{0x40};
        CHECK(code_of(bytes) == ws::ErrorCode::Corrupt);
    }
    SECTION("trailing bytes") {
        auto bytes = good;
        bytes.push_back(std::byte{0});
        CHECK(code_of(bytes) == ws::ErrorCode::Corrupt);
    }
    SECTION("other chunk size") {
        auto bytes = good;
        bytes.at(7) = std::byte{4};
        reseal(bytes);
        CHECK(code_of(bytes) == ws::ErrorCode::Unsupported);
    }
    SECTION("invalid key") {
        auto bytes = good;
        for (std::size_t i = 8; i < 24; ++i) {
            bytes.at(i) = std::byte{0};
        }
        reseal(bytes);
        CHECK(code_of(bytes) == ws::ErrorCode::Corrupt);
    }
    SECTION("unknown encoding") {
        auto bytes = good;
        bytes.at(6) = std::byte{9};
        reseal(bytes);
        CHECK(code_of(bytes) == ws::ErrorCode::Unsupported);
    }
    SECTION("distance outside the symmetric range") {
        auto bytes = good;
        bytes.at(chunk_header_size) = std::byte{0x00};
        bytes.at(chunk_header_size + 1) = std::byte{0x80};
        reseal(bytes);
        CHECK(code_of(bytes) == ws::ErrorCode::Corrupt);
    }
}
