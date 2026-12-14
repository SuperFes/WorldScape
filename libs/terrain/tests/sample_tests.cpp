#include <ws/terrain/sample.hpp>

#include <catch2/catch_test_macros.hpp>

#include <limits>

using ws::terrain::distance_max;
using ws::terrain::distance_min;
using ws::terrain::quantize_distance;

TEST_CASE("distances quantize to 1/256 of a sample spacing", "[terrain][sample]") {
    CHECK(quantize_distance(0.0) == 0);
    CHECK(quantize_distance(-0.0) == 0);
    CHECK(quantize_distance(1.0) == 256);
    CHECK(quantize_distance(-1.0) == -256);
    CHECK(quantize_distance(0.5 / 256) == 1); // ties round away from zero
    CHECK(quantize_distance(-0.5 / 256) == -1);
    CHECK(quantize_distance(0.49 / 256) == 0);
    CHECK(ws::terrain::distance_spacings(quantize_distance(3.25)) == 3.25);
}

TEST_CASE("distances saturate symmetrically", "[terrain][sample]") {
    CHECK(quantize_distance(1000.0) == distance_max);
    CHECK(quantize_distance(-1000.0) == distance_min);
    CHECK(quantize_distance(std::numeric_limits<double>::infinity()) == distance_max);
    CHECK(quantize_distance(-std::numeric_limits<double>::infinity()) == distance_min);
    CHECK(distance_min == -distance_max);
}

TEST_CASE("the default sample is open space", "[terrain][sample]") {
    constexpr ws::terrain::Sample s{};
    CHECK(s == ws::terrain::open_space);
    CHECK(s.distance == distance_max);
    CHECK(s.material == ws::terrain::material_none);
}
