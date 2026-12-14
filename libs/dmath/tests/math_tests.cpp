#include <ws/dmath/math.hpp>

#include <catch2/catch_test_macros.hpp>

#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

namespace dm = ws::dmath;

namespace {

constexpr double qnan = std::numeric_limits<double>::quiet_NaN();
constexpr double inf = std::numeric_limits<double>::infinity();

// Distance in representable doubles; 0 when equal, including +0 vs -0.
std::uint64_t ulps(double a, double b) {
    const auto ordered = [](double v) {
        const auto bits = std::bit_cast<std::int64_t>(v);
        return bits < 0 ? std::numeric_limits<std::int64_t>::min() - bits : bits;
    };
    const std::int64_t ia = ordered(a);
    const std::int64_t ib = ordered(b);
    return ia > ib ? static_cast<std::uint64_t>(ia) - static_cast<std::uint64_t>(ib)
                   : static_cast<std::uint64_t>(ib) - static_cast<std::uint64_t>(ia);
}

// Evenly spread inputs over [lo, hi] with an irrational step so they avoid special points.
template <typename F>
void for_inputs(double lo, double hi, int count, const F& check) {
    const double step = (hi - lo) / static_cast<double>(count);
    for (int i = 0; i <= count; ++i) {
        // NOLINTNEXTLINE(modernize-use-std-numbers): any offset that avoids integers will do.
        check(lo + (step * (static_cast<double>(i) + 0.318309886)));
    }
}

template <typename Ours, typename Reference>
std::uint64_t worst_ulps(double lo, double hi, Ours ours, Reference reference) {
    std::uint64_t worst = 0;
    for_inputs(lo, hi, 20'000, [&](double x) {
        const std::uint64_t d = ulps(ours(x), reference(x));
        worst = d > worst ? d : worst;
    });
    return worst;
}

struct Fnv {
    std::uint64_t state = 0xcbf29ce484222325ULL;
    void add(double v) {
        auto bits = std::bit_cast<std::uint64_t>(v);
        for (int i = 0; i < 8; ++i) {
            state = (state ^ (bits & 0xffU)) * 0x100000001b3ULL;
            bits >>= 8U;
        }
    }
};

} // namespace

TEST_CASE("sin and cos match the platform within 1 ulp", "[dmath]") {
    const auto ours_sin = [](double x) { return dm::sin(x); };
    const auto ours_cos = [](double x) { return dm::cos(x); };
    const auto ref_sin = [](double x) { return std::sin(x); };
    const auto ref_cos = [](double x) { return std::cos(x); };
    CHECK(worst_ulps(-10.0, 10.0, ours_sin, ref_sin) <= 1);
    CHECK(worst_ulps(-10.0, 10.0, ours_cos, ref_cos) <= 1);
    CHECK(worst_ulps(-1.0e6, 1.0e6, ours_sin, ref_sin) <= 1);
    CHECK(worst_ulps(-1.0e6, 1.0e6, ours_cos, ref_cos) <= 1);
    CHECK(worst_ulps(-1.0e-6, 1.0e-6, ours_sin, ref_sin) <= 1);
}

TEST_CASE("sincos agrees with sin and cos", "[dmath]") {
    for_inputs(-100.0, 100.0, 5'000, [](double x) {
        const dm::SinCos sc = dm::sincos(x);
        CHECK(sc.sin == dm::sin(x));
        CHECK(sc.cos == dm::cos(x));
    });
}

TEST_CASE("sin and cos are exact or odd/even where they must be", "[dmath]") {
    CHECK(dm::sin(0.0) == 0.0);
    CHECK(std::signbit(dm::sin(-0.0)));
    CHECK(dm::cos(0.0) == 1.0);
    for_inputs(-50.0, 50.0, 2'000, [](double x) {
        CHECK(dm::sin(-x) == -dm::sin(x));
        CHECK(dm::cos(-x) == dm::cos(x));
    });
    CHECK(std::isnan(dm::sin(inf)));
    CHECK(std::isnan(dm::cos(-inf)));
    CHECK(std::isnan(dm::sin(qnan)));
}

TEST_CASE("atan and atan2 match the platform within 1 ulp", "[dmath]") {
    CHECK(worst_ulps(
              -20.0, 20.0, [](double x) { return dm::atan(x); },
              [](double x) { return std::atan(x); }) <= 1);
    CHECK(worst_ulps(
              -1.0e30, 1.0e30, [](double x) { return dm::atan(x); },
              [](double x) { return std::atan(x); }) <= 1);
    for (const double x : {3.0, -3.0, 0.25, -0.25, 1.0e-300, -7.5e200}) {
        CHECK(worst_ulps(
                  -10.0, 10.0, [x](double y) { return dm::atan2(y, x); },
                  [x](double y) { return std::atan2(y, x); }) <= 2);
    }
}

TEST_CASE("atan2 follows the standard's special cases", "[dmath]") {
    CHECK(dm::atan2(0.0, 1.0) == 0.0);
    CHECK(std::signbit(dm::atan2(-0.0, 1.0)));
    CHECK(dm::atan2(0.0, -1.0) == dm::pi);
    CHECK(dm::atan2(-0.0, -1.0) == -dm::pi);
    CHECK(dm::atan2(0.0, -0.0) == dm::pi);
    CHECK(dm::atan2(1.0, 0.0) == dm::half_pi);
    CHECK(dm::atan2(-1.0, 0.0) == -dm::half_pi);
    CHECK(dm::atan2(1.0, inf) == 0.0);
    CHECK(dm::atan2(1.0, -inf) == dm::pi);
    CHECK(dm::atan2(inf, inf) == std::atan2(inf, inf));
    CHECK(dm::atan2(-inf, -inf) == std::atan2(-inf, -inf));
    CHECK(dm::atan2(inf, 5.0) == dm::half_pi);
    CHECK(std::isnan(dm::atan2(qnan, 1.0)));
    CHECK(std::isnan(dm::atan2(1.0, qnan)));
}

TEST_CASE("asin and acos stay close to the platform and refuse |x| > 1", "[dmath]") {
    CHECK(worst_ulps(
              -1.0, 1.0, [](double x) { return dm::asin(x); },
              [](double x) { return std::asin(x); }) <= 2);
    CHECK(worst_ulps(
              -1.0, 1.0, [](double x) { return dm::acos(x); },
              [](double x) { return std::acos(x); }) <= 2);
    CHECK(dm::asin(1.0) == dm::half_pi);
    CHECK(dm::acos(-1.0) == dm::pi);
    CHECK(dm::acos(1.0) == 0.0);
    CHECK(std::isnan(dm::asin(1.0000000000000002)));
    CHECK(std::isnan(dm::acos(-2.0)));
    CHECK(std::isnan(dm::asin(qnan)));
}

TEST_CASE("exp matches the platform within 1 ulp and saturates", "[dmath]") {
    CHECK(worst_ulps(
              -1.0, 1.0, [](double x) { return dm::exp(x); },
              [](double x) { return std::exp(x); }) <= 1);
    CHECK(worst_ulps(
              -700.0, 700.0, [](double x) { return dm::exp(x); },
              [](double x) { return std::exp(x); }) <= 1);
    CHECK(dm::exp(0.0) == 1.0);
    CHECK(dm::exp(710.0) == inf);
    CHECK(dm::exp(-746.0) == 0.0);
    CHECK(dm::exp(-inf) == 0.0);
    CHECK(dm::exp(inf) == inf);
    CHECK(std::isnan(dm::exp(qnan)));
    // Subnormal results.
    CHECK(ulps(dm::exp(-740.0), std::exp(-740.0)) <= 1);
}

TEST_CASE("log matches the platform within 1 ulp", "[dmath]") {
    CHECK(worst_ulps(
              0.5, 2.0, [](double x) { return dm::log(x); },
              [](double x) { return std::log(x); }) <= 1);
    CHECK(worst_ulps(
              1.0e-300, 1.0e300, [](double x) { return dm::log(x); },
              [](double x) { return std::log(x); }) <= 1);
    CHECK(dm::log(1.0) == 0.0);
    CHECK(ulps(dm::log(5.0e-324), std::log(5.0e-324)) <= 1);
    CHECK(dm::log(0.0) == -inf);
    CHECK(dm::log(inf) == inf);
    CHECK(std::isnan(dm::log(-1.0)));
    CHECK(std::isnan(dm::log(qnan)));
}

TEST_CASE("pow is close to the platform and handles signs", "[dmath]") {
    for_inputs(0.001, 1000.0, 2'000, [](double x) {
        for (const double y : {-7.5, -2.0, -0.5, 0.5, 1.5, 3.0, 9.25}) {
            const double ours = dm::pow(x, y);
            const double reference = std::pow(x, y);
            CHECK(std::fabs(ours - reference) <= 1e-13 * std::fabs(reference));
        }
    });
    CHECK(dm::pow(2.0, 0.0) == 1.0);
    CHECK(dm::pow(qnan, 0.0) == 1.0);
    CHECK(dm::pow(0.0, 2.0) == 0.0);
    CHECK(dm::pow(0.0, -1.0) == inf);
    CHECK(std::fabs(dm::pow(-2.0, 3.0) + 8.0) < 1e-13);
    CHECK(std::fabs(dm::pow(-2.0, 2.0) - 4.0) < 1e-13);
    CHECK(std::isnan(dm::pow(-2.0, 0.5)));
}

// The value below was produced by one build; every compiler, platform and build type must
// reproduce it bit for bit. A change means the generated worlds change too.
TEST_CASE("results are bit-identical across builds", "[dmath][determinism]") {
    Fnv fnv;
    for_inputs(-1.0e4, 1.0e4, 50'000, [&](double x) {
        fnv.add(dm::sin(x));
        fnv.add(dm::cos(x));
        fnv.add(dm::atan(x));
        fnv.add(dm::atan2(x, (0.37 * x) - 11.0));
        fnv.add(dm::exp(x * 0.07));
        fnv.add(dm::log(std::fabs(x) + 1e-3));
        fnv.add(dm::pow(std::fabs(x) * 0.01, 1.7));
    });
    for_inputs(-1.0, 1.0, 10'000, [&](double x) {
        fnv.add(dm::asin(x));
        fnv.add(dm::acos(x));
    });
    INFO("hash " << std::to_string(fnv.state));
    CHECK(fnv.state == 0xbaaa31c0dd66d6cfULL);
}
