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
constexpr double length = 200.0 * wavelength;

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

TEST_CASE("meanders bend about as often and as far as their wavelength and angle say",
          "[world][meander]") {
    const double angle = 1.2;
    const auto points = course(angle, 1000.0);
    // About two crossings of the axis for each wavelength down the valley.
    const double per_wavelength = static_cast<double>(crossings(points)) / (length / wavelength);
    CHECK(per_wavelength > 1.0);
    CHECK(per_wavelength < 3.0);
    // Longer than the axis, but no longer than the wildest reaches would make it.
    const double sinuosity = path_length(points) / length;
    CHECK(sinuosity > 1.05);
    CHECK(sinuosity < std::exp(0.25 * (1.25 * angle) * (1.25 * angle)));
    // Strays past its typical bend, but rarely past its reach.
    std::size_t beyond = 0;
    double widest = 0.0;
    for (const MeanderPoint& p : points) {
        widest = std::max(widest, std::abs(p.y));
        if (std::abs(p.y) > meander_reach(wavelength, angle)) {
            ++beyond;
        }
    }
    CHECK(widest > meander_amplitude(wavelength, angle));
    CHECK(static_cast<double>(beyond) < 0.01 * static_cast<double>(points.size()));
}

TEST_CASE("meanders vary from bend to bend and reach to reach", "[world][meander]") {
    const double angle = 1.2;
    const auto points = course(angle, 1000.0);
    // Distances between crossings of the axis spread widely about their mean.
    std::vector<double> gaps;
    double last = 0.0;
    for (std::size_t i = 1; i < points.size(); ++i) {
        if ((points[i - 1].y < 0.0) != (points[i].y < 0.0)) {
            gaps.push_back(points[i].x - last);
            last = points[i].x;
        }
    }
    REQUIRE(gaps.size() > 10);
    double mean = 0.0;
    for (const double g : gaps) {
        mean += g;
    }
    mean /= static_cast<double>(gaps.size());
    double spread = 0.0;
    for (const double g : gaps) {
        spread += (g - mean) * (g - mean);
    }
    spread = std::sqrt(spread / static_cast<double>(gaps.size()));
    CHECK(spread > 0.3 * mean);
    // Some reaches of a few wavelengths run nearly straight, others wind well past a typical bend.
    const double reach = 4.0 * wavelength;
    std::vector<double> widest(static_cast<std::size_t>(length / reach), 0.0);
    for (const MeanderPoint& p : points) {
        const auto r = std::min(widest.size() - 1, static_cast<std::size_t>(p.x / reach));
        widest[r] = std::max(widest[r], std::abs(p.y));
    }
    const auto [calm, wild] = std::ranges::minmax(widest);
    CHECK(calm < 0.5 * meander_amplitude(wavelength, angle));
    CHECK(wild > meander_amplitude(wavelength, angle));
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
