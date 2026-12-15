#include <ws/world/meander.hpp>

#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

using namespace ws::world;
using Catch::Matchers::WithinRel;

namespace {

constexpr double wavelength = 100.0;
constexpr double length = 200.0 * wavelength;
// Meanders repeat every 11 channel widths.
constexpr double width = wavelength / 11.0;

Meanders meanders(double angle, double limit, std::uint64_t seed = 7) {
    const std::vector<MeanderStation> stations{
        {.x = 0.0, .wavelength = wavelength, .angle = angle, .limit = limit, .width = width},
        {.x = length, .wavelength = wavelength, .angle = angle, .limit = limit, .width = width}};
    return meander(stations, length, seed);
}

std::vector<MeanderPoint> course(double angle, double limit, std::uint64_t seed = 7) {
    return meanders(angle, limit, seed).course;
}

double distance(const MeanderPoint& a, const MeanderPoint& b) {
    return std::hypot(b.x - a.x, b.y - a.y);
}

// Nearest any of `points` comes to any of `others`.
double nearest(const std::vector<MeanderPoint>& points, const std::vector<MeanderPoint>& others) {
    double least = std::numeric_limits<double>::infinity();
    for (const MeanderPoint& p : points) {
        for (const MeanderPoint& q : others) {
            if (std::abs(q.x - p.x) < least) {
                least = std::min(least, distance(p, q));
            }
        }
    }
    return least;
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
        {.x = 0.0, .wavelength = wavelength, .angle = 0.0, .limit = 1000.0, .width = width},
        {.x = 0.5 * length, .wavelength = wavelength, .angle = 0.0, .limit = 1000.0, .width = width},
        {.x = 0.55 * length, .wavelength = wavelength, .angle = 1.3, .limit = 1000.0, .width = width},
        {.x = length, .wavelength = wavelength, .angle = 1.3, .limit = 1000.0, .width = width}};
    double first = 0.0;
    double second = 0.0;
    for (const MeanderPoint& p : meander(stations, length, 11).course) {
        (p.x < 0.5 * length ? first : second) =
            std::max(p.x < 0.5 * length ? first : second, std::abs(p.y));
    }
    CHECK(first < 0.05 * meander_amplitude(wavelength, 1.3));
    CHECK(second > 0.8 * meander_amplitude(wavelength, 1.3));
}

TEST_CASE("a meandering channel never loops back across the neck of a bend", "[world][meander]") {
    const auto points = course(1.6, 1000.0);
    double along = 0.0;
    std::vector<double> s{0.0};
    for (std::size_t i = 1; i < points.size(); ++i) {
        along += distance(points[i - 1], points[i]);
        s.push_back(along);
    }
    for (std::size_t i = 0; i < points.size(); ++i) {
        for (std::size_t j = i + 1; j < points.size(); ++j) {
            if (s[j] - s[i] > 0.5 * wavelength) {
                REQUIRE(distance(points[i], points[j]) >= 1.5 * width);
            }
        }
    }
}

TEST_CASE("bends a river cut off lie across its floodplain as oxbows", "[world][meander]") {
    const double limit = 3.0 * wavelength;
    const Meanders m = meanders(1.2, limit);
    REQUIRE(m.oxbows.size() > 5);
    double previous = 0.0;
    for (const Oxbow& oxbow : m.oxbows) {
        REQUIRE(oxbow.points.size() > 1);
        // Youngest first, the youngest cut off as the river took its present course.
        CHECK(oxbow.age >= previous);
        CHECK(oxbow.age < 1.0);
        previous = oxbow.age;
        // Only what the channel left of them, on the floodplain, long enough to be seen.
        CHECK(nearest(oxbow.points, m.course) >= 1.5 * width);
        double run = 0.0;
        for (std::size_t i = 1; i < oxbow.points.size(); ++i) {
            run += distance(oxbow.points[i - 1], oxbow.points[i]);
        }
        CHECK(run >= 0.25 * wavelength);
        for (const MeanderPoint& p : oxbow.points) {
            REQUIRE(std::abs(p.y) <= limit);
        }
    }
    CHECK(m.oxbows.front().age < 1.0 / 12.0);
    CHECK(m.oxbows.back().age > 0.5);
}

TEST_CASE("younger channels wear away the oxbows they pass", "[world][meander]") {
    const Meanders m = meanders(1.4, 1000.0);
    REQUIRE(m.oxbows.size() > 5);
    for (std::size_t young = 0; young < m.oxbows.size(); ++young) {
        for (std::size_t old = young + 1; old < m.oxbows.size(); ++old) {
            REQUIRE(nearest(m.oxbows[old].points, m.oxbows[young].points) >= 1.5 * width);
        }
    }
}

TEST_CASE("straighter rivers cut off fewer bends", "[world][meander]") {
    CHECK(meanders(0.3, 1000.0).oxbows.empty());
    CHECK(meanders(0.0, 1000.0).oxbows.empty());
    CHECK(meanders(0.8, 1000.0).oxbows.size() < meanders(1.2, 1000.0).oxbows.size());
    // A channel of no width has no banks to close across a neck.
    const std::vector<MeanderStation> stations{
        {.x = 0.0, .wavelength = wavelength, .angle = 1.4, .limit = 1000.0},
        {.x = length, .wavelength = wavelength, .angle = 1.4, .limit = 1000.0}};
    CHECK(meander(stations, length, 7).oxbows.empty());
}

TEST_CASE("meanders are deterministic and differ by seed", "[world][meander][determinism]") {
    const Meanders first = meanders(1.2, 1000.0, 5);
    const Meanders again = meanders(1.2, 1000.0, 5);
    const auto& a = first.course;
    const auto& b = again.course;
    const auto c = course(1.2, 1000.0, 6);
    REQUIRE(a.size() == b.size());
    for (std::size_t i = 0; i < a.size(); ++i) {
        REQUIRE(a[i].x == b[i].x);
        REQUIRE(a[i].y == b[i].y);
    }
    REQUIRE(first.oxbows.size() == again.oxbows.size());
    for (std::size_t k = 0; k < first.oxbows.size(); ++k) {
        REQUIRE(first.oxbows[k].age == again.oxbows[k].age);
        REQUIRE(first.oxbows[k].points.size() == again.oxbows[k].points.size());
        for (std::size_t i = 0; i < first.oxbows[k].points.size(); ++i) {
            REQUIRE(first.oxbows[k].points[i].x == again.oxbows[k].points[i].x);
            REQUIRE(first.oxbows[k].points[i].y == again.oxbows[k].points[i].y);
        }
    }
    bool differs = a.size() != c.size();
    for (std::size_t i = 0; !differs && i < a.size(); ++i) {
        differs = a[i].y != c[i].y;
    }
    CHECK(differs);
}
