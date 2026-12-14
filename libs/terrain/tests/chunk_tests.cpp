#include <ws/terrain/chunk.hpp>

#include <catch2/catch_test_macros.hpp>

#include <vector>

using ws::terrain::chunk_edge;
using ws::terrain::chunk_volume;
using ws::terrain::ChunkSamples;
using ws::terrain::Sample;

namespace {

constexpr Sample rock{.distance = -512, .material = 7};

} // namespace

TEST_CASE("chunk samples index x fastest", "[terrain][chunk]") {
    CHECK(ChunkSamples::index(0, 0, 0) == 0);
    CHECK(ChunkSamples::index(1, 0, 0) == 1);
    CHECK(ChunkSamples::index(0, 1, 0) == chunk_edge);
    CHECK(ChunkSamples::index(0, 0, 1) == std::size_t{chunk_edge} * chunk_edge);
    CHECK(ChunkSamples::index(chunk_edge - 1, chunk_edge - 1, chunk_edge - 1) == chunk_volume - 1);
}

TEST_CASE("a new chunk is uniform open space", "[terrain][chunk]") {
    const ChunkSamples samples;
    CHECK(samples.is_uniform());
    CHECK(samples.uniform_value() == ws::terrain::open_space);
    CHECK(samples.at(31, 0, 17) == ws::terrain::open_space);
}

TEST_CASE("setting a sample expands a uniform chunk", "[terrain][chunk]") {
    auto samples = ChunkSamples::filled(rock);
    samples.set(3, 4, 5, rock);
    CHECK(samples.is_uniform());

    samples.set(3, 4, 5, ws::terrain::open_space);
    REQUIRE_FALSE(samples.is_uniform());
    CHECK(samples.at(3, 4, 5) == ws::terrain::open_space);
    CHECK(samples.at(4, 4, 5) == rock);
    CHECK(samples.dense().size() == chunk_volume);
}

TEST_CASE("compact collapses equal samples only", "[terrain][chunk]") {
    auto samples = ChunkSamples::filled(rock);
    samples.set(0, 0, 0, ws::terrain::open_space);
    CHECK_FALSE(samples.compact());

    samples.set(0, 0, 0, rock);
    CHECK(samples.compact());
    CHECK(samples.is_uniform());
    CHECK(samples.uniform_value() == rock);
    CHECK_FALSE(samples.compact());
}

TEST_CASE("chunk equality compares contents, not storage", "[terrain][chunk]") {
    const auto uniform = ChunkSamples::filled(rock);
    const auto dense = ChunkSamples::from_dense(std::vector<Sample>(chunk_volume, rock));
    CHECK(uniform == dense);
    CHECK(dense == uniform);

    auto different = dense;
    different.set(31, 31, 31, ws::terrain::open_space);
    CHECK(different != uniform);
    CHECK(different != dense);
    CHECK(uniform != ChunkSamples{});
}
