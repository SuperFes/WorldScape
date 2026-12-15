#include <ws/noise/fractal.hpp>

#include "octaves.hpp"

#include <ws/dmath/hash.hpp>
#include <ws/noise/simplex.hpp>

#include <cmath>
#include <cstdint>

namespace ws::noise {
namespace {

using detail::band_weight;
using detail::check;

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
