#include <ws/world/meander.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

using namespace ws::world;
using Catch::Matchers::WithinRel;

namespace {

constexpr double wavelength = 100.0;
constexpr double length = 60.0 * wavelength;

std::vector<MeanderPoint> course(double angle, double limit, std::uint64_t seed = 7) {
    const std::vector<MeanderStation> stations{
        {.x = 0.0, .wavelength = wavelength, .angle = angle, .limit = limit},
        {.x = length, .wavelength = wavelength, .angle = angle, .limit = limit}};
    return meander(stations, length, seed);
}

double path_length(const std::vector<MeanderPoint>& points) {
    double total = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        total += std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y);
    }
    return total;
}

std::size_t crossings(const std::vector<MeanderPoint>& points) {
    std::size_t n = 0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        if ((points[i - 1].y < 0.0) != (points[i].y < 0.0)) {
            ++n;
        }
    }
    return n;
}

} // namespace

TEST_CASE("a channel that does not turn runs straight down its axis", "[world][meander]") {
    const auto points = course(0.0, 1000.0);
    REQUIRE(points.size() > 2);
    for (const MeanderPoint& p : points) {
        REQUIRE(p.y == 0.0);
    }
    CHECK(points.front().x == 0.0);
    CHECK(points.back().x == length);
}

TEST_CASE("a meandering channel starts and ends on its axis", "[world][meander]") {
    const auto points = course(1.4, 1000.0);
    CHECK(points.front().x == 0.0);
    CHECK(points.front().y == 0.0);
    CHECK(points.back().x == length);
    CHECK(points.back().y == 0.0);
}

TEST_CASE("meanders bend as often and as far as their wavelength and angle say",
          "[world][meander]") {
    // About two crossings of the axis for each wavelength down the valley.
    const auto points = course(1.2, 1000.0);
    const double per_wavelength = static_cast<double>(crossings(points)) / (length / wavelength);
    CHECK(per_wavelength > 1.5);
    CHECK(per_wavelength < 2.5);
    // A sine-generated curve turning up to 1.2 radians is 1/J0(1.2) = 1.49 times as long as its
    // axis.
    CHECK_THAT(path_length(points) / length, WithinRel(1.49, 0.15));
    // And strays farther than its typical bend, but no farther than its largest.
    double widest = 0.0;
    for (const MeanderPoint& p : points) {
        widest = std::max(widest, std::abs(p.y));
    }
    CHECK(widest > meander_amplitude(wavelength, 1.2));
    CHECK(widest < 1.1 * meander_reach(wavelength, 1.2));
}

TEST_CASE("steeper turns make longer, wider meanders", "[world][meander]") {
    CHECK(path_length(course(0.4, 1000.0)) < path_length(course(1.0, 1000.0)));
    CHECK(path_length(course(1.0, 1000.0)) < path_length(course(1.6, 1000.0)));
    CHECK(meander_amplitude(wavelength, 0.4) < meander_amplitude(wavelength, 1.0));
    CHECK(meander_amplitude(wavelength, 1.0) < meander_amplitude(wavelength, 1.6));
    // Amplitude is in proportion to the wavelength, so meanders look alike at any size.
    CHECK_THAT(meander_amplitude(10.0 * wavelength, 1.0),
               WithinRel(10.0 * meander_amplitude(wavelength, 1.0), 1e-12));
}

TEST_CASE("a meandering channel never strays past its limit", "[world][meander]") {
    const double limit = 0.5 * meander_amplitude(wavelength, 1.6);
    for (const MeanderPoint& p : course(1.6, limit)) {
        REQUIRE(std::abs(p.y) <= limit);
    }
}

TEST_CASE("meanders follow their stations along the river", "[world][meander]") {
    // Straight in the first half, meandering in the second.
    const std::vector<MeanderStation> stations{
        {.x = 0.0, .wavelength = wavelength, .angle = 0.0, .limit = 1000.0},
        {.x = 0.5 * length, .wavelength = wavelength, .angle = 0.0, .limit = 1000.0},
        {.x = 0.55 * length, .wavelength = wavelength, .angle = 1.3, .limit = 1000.0},
        {.x = length, .wavelength = wavelength, .angle = 1.3, .limit = 1000.0}};
    double first = 0.0;
    double second = 0.0;
    for (const MeanderPoint& p : meander(stations, length, 11)) {
        (p.x < 0.5 * length ? first : second) =
            std::max(p.x < 0.5 * length ? first : second, std::abs(p.y));
    }
    CHECK(first < 0.05 * meander_amplitude(wavelength, 1.3));
    CHECK(second > 0.8 * meander_amplitude(wavelength, 1.3));
}

TEST_CASE("meanders are deterministic and differ by seed", "[world][meander][determinism]") {
    const auto a = course(1.2, 1000.0, 5);
    const auto b = course(1.2, 1000.0, 5);
    const auto c = course(1.2, 1000.0, 6);
    REQUIRE(a.size() == b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        REQUIRE(a[i].x == b[i].x);
        REQUIRE(a[i].y == b[i].y);
    }
    bool differs = a.size() != c.size();
    for (std::size_t i = 0; !differs && i < a.size(); ++i) {
        differs = a[i].y != c[i].y;
    }
    CHECK(differs);
}
