#include <ws/noise/fractal.hpp>

#include <ws/core/assert.hpp>
#include <ws/dmath/hash.hpp>
#include <ws/noise/simplex.hpp>

#include <cmath>
#include <cstdint>

namespace ws::noise {
namespace {

bool within(double v, double lo, double hi) noexcept {
    return v > lo && v < hi;
}

void check(const Fractal& f) {
    const bool octaves_ok = f.octaves >= 1 && f.octaves <= 32;
    WS_ASSERT(octaves_ok, "fractal octaves must be in [1, 32]");
    WS_ASSERT(within(f.frequency, 0.0, no_cutoff), "fractal frequency must be finite and > 0");
    WS_ASSERT(within(f.lacunarity, 1.0, no_cutoff), "fractal lacunarity must be finite and > 1");
    const bool gain_ok = f.gain > 0.0 && f.gain <= 1.0;
    WS_ASSERT(gain_ok, "fractal gain must be in (0, 1]");
}

// 1 at or below cutoff / 2, 0 at or above cutoff, smooth between.
double band_weight(double frequency, double cutoff) noexcept {
    const double t = std::fmin(std::fmax((cutoff / frequency) - 1.0, 0.0), 1.0);
    return t * t * (3.0 - (2.0 * t));
}

template <typename Shape>
double sum_octaves(std::uint64_t seed, const Fractal& f, double x, double y, double z,
                   double cutoff, Shape shape) {
    check(f);
    double total = 0.0;
    double frequency = f.frequency;
    double amplitude = 1.0;
    for (int octave = 0; octave < f.octaves; ++octave) {
        const double weight = band_weight(frequency, cutoff);
        if (weight == 0.0) {
            break;
        }
        const double n =
            simplex3(dmath::hash(seed, octave), x * frequency, y * frequency, z * frequency);
        total += amplitude * weight * shape(n);
        frequency *= f.lacunarity;
        amplitude *= f.gain;
    }
    return total;
}

} // namespace

double fbm(std::uint64_t seed, const Fractal& fractal, double x, double y, double z,
           double cutoff) {
    return sum_octaves(seed, fractal, x, y, z, cutoff, [](double n) { return n; });
}

double ridged(std::uint64_t seed, const Fractal& fractal, double x, double y, double z,
              double cutoff) {
    return sum_octaves(seed, fractal, x, y, z, cutoff, [](double n) {
        const double crest = 1.0 - std::fabs(n);
        return crest * crest;
    });
}

double amplitude_bound(const Fractal& fractal) {
    check(fractal);
    double total = 0.0;
    double amplitude = 1.0;
    for (int octave = 0; octave < fractal.octaves; ++octave) {
        total += amplitude;
        amplitude *= fractal.gain;
    }
    return total;
}

} // namespace ws::noise
