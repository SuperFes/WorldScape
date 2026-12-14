#include <ws/planet/fields_codec.hpp>

#include <ws/core/bytes.hpp>
#include <ws/tectonics/simulation.hpp>
#include <ws/testing/unwrap.hpp>

#include <catch2/catch_test_macros.hpp>

#include <cstddef>
#include <cstdint>
#include <vector>

using namespace ws::planet;
using ws::testing::unwrap;
namespace tectonics = ws::tectonics;

namespace {

PlanetFields sample_fields() {
    tectonics::Simulation sim = unwrap(tectonics::Simulation::create(
        tectonics::Settings{.seed = 11, .cells = 2'562, .plates = 8, .duration_myr = 20.0}));
    sim.run();
    return unwrap(from_simulation(sim));
}

FieldsCodec codec() {
    return unwrap(FieldsCodec::create());
}

// Recomputes the checksum after a test edits the bytes, so the edit reaches validation.
void reseal(std::vector<std::byte>& bytes) {
    const std::span<const std::byte> all{bytes};
    const std::uint32_t crc =
        ws::crc32c(all.subspan(fields_header_size), ws::crc32c(all.first(24)));
    for (std::size_t i = 0; i < 4; ++i) {
        bytes.at(24 + i) = static_cast<std::byte>((crc >> (8U * i)) & 0xFFU);
    }
}

} // namespace

TEST_CASE("planet fields survive encoding exactly", "[planet][codec]") {
    auto c = codec();
    const PlanetFields fields = sample_fields();
    const auto bytes = unwrap(c.encode(fields));
    CHECK(unwrap(c.decode(bytes)) == fields);
    // 15 bytes of fields per cell before compression; low mantissa bytes are noise, the rest
    // compresses well.
    CHECK(bytes.size() < fields.cell_count() * 15 * 3 / 4);
}

TEST_CASE("invalid fields are not encoded", "[planet][codec]") {
    auto c = codec();
    PlanetFields fields = sample_fields();
    fields.crust_thickness_km.front() = -1.0F;
    CHECK(c.encode(fields).error().code == ws::ErrorCode::InvalidArgument);
}

TEST_CASE("any damaged byte is refused", "[planet][codec]") {
    auto c = codec();
    const auto bytes = unwrap(c.encode(sample_fields()));
    for (std::size_t i = 0; i < bytes.size(); i += 7) {
        auto damaged = bytes;
        damaged.at(i) ^= std::byte{0x01};
        CHECK_FALSE(c.decode(damaged));
    }
}

TEST_CASE("planet fields codec classifies what it refuses", "[planet][codec]") {
    auto c = codec();
    const auto good = unwrap(c.encode(sample_fields()));
    auto code_of = [&c](const std::vector<std::byte>& bytes) {
        auto result = c.decode(bytes);
        REQUIRE_FALSE(result);
        return result.error().code;
    };

    SECTION("too short") {
        CHECK(code_of(std::vector<std::byte>(10)) == ws::ErrorCode::Parse);
    }
    SECTION("not planet fields") {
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
    SECTION("reserved bits set") {
        auto bytes = good;
        bytes.at(6) = std::byte{1};
        reseal(bytes);
        CHECK(code_of(bytes) == ws::ErrorCode::Corrupt);
    }
    SECTION("impossible frequency") {
        auto bytes = good;
        bytes.at(8) = std::byte{0};
        bytes.at(9) = std::byte{0};
        bytes.at(10) = std::byte{0x10};
        reseal(bytes);
        CHECK(code_of(bytes) == ws::ErrorCode::Corrupt);
    }
    SECTION("frequency that disagrees with the payload") {
        auto bytes = good;
        bytes.at(8) = static_cast<std::byte>(std::to_integer<unsigned>(bytes.at(8)) + 1);
        reseal(bytes);
        CHECK(code_of(bytes) == ws::ErrorCode::Corrupt);
    }
}

TEST_CASE("a well-formed payload holding impossible values is refused", "[planet][codec]") {
    auto c = codec();
    const PlanetFields fields = sample_fields();
    const std::size_t cells = fields.cell_count();
    // All planes zero: every thickness is 0 km, which no crust can be.
    const std::vector<std::byte> raw(cells * 15);
    auto compressor = unwrap(ws::zstd::Compressor::create());
    const auto payload = unwrap(compressor.compress(raw));
    auto bytes = unwrap(c.encode(fields));
    bytes.resize(fields_header_size);
    bytes.insert(bytes.end(), payload.begin(), payload.end());
    const auto size = static_cast<std::uint32_t>(payload.size());
    for (std::size_t i = 0; i < 4; ++i) {
        bytes.at(20 + i) = static_cast<std::byte>((size >> (8U * i)) & 0xFFU);
    }
    reseal(bytes);
    const auto result = c.decode(bytes);
    REQUIRE_FALSE(result);
    CHECK(result.error().code == ws::ErrorCode::Corrupt);
}
