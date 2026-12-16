#include <ws/noise/fractal.hpp>

#include "octaves.hpp"

#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>
#include <ws/noise/simplex.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ws::noise {
namespace {

using detail::band_weight;
using detail::check;

using Rotation = std::array<double, 9>;

constexpr std::size_t max_octaves = 32;
constexpr std::uint64_t rotation_seed = 0x6f63746176657321ULL;

// A uniformly random rotation from three uniforms (Shoemake's quaternion).
Rotation random_rotation(std::uint64_t bits) noexcept {
    const double a = dmath::unit_double(dmath::hash(bits, 0));
    const dmath::SinCos b = dmath::sincos(dmath::two_pi * dmath::unit_double(dmath::hash(bits, 1)));
    const dmath::SinCos c = dmath::sincos(dmath::two_pi * dmath::unit_double(dmath::hash(bits, 2)));
    const double lo = dmath::sqrt(1.0 - a);
    const double hi = dmath::sqrt(a);
    const double w = hi * c.cos;
    const double x = lo * b.sin;
    const double y = lo * b.cos;
    const double z = hi * c.sin;
    return {1.0 - (2.0 * ((y * y) + (z * z))), 2.0 * ((x * y) - (z * w)),
            2.0 * ((x * z) + (y * w)),         2.0 * ((x * y) + (z * w)),
            1.0 - (2.0 * ((x * x) + (z * z))), 2.0 * ((y * z) - (x * w)),
            2.0 * ((x * z) - (y * w)),         2.0 * ((y * z) + (x * w)),
            1.0 - (2.0 * ((x * x) + (y * y)))};
}

// Every octave is read turned its own way: with the lattices of octaves a factor of two apart
// lined up, the noise's lattice planes would add up across octaves into straight features.
const std::array<Rotation, max_octaves>& octave_rotations() noexcept {
    static const std::array<Rotation, max_octaves> table = [] {
        std::array<Rotation, max_octaves> out{};
        for (std::size_t i = 0; i < out.size(); ++i) {
            out.at(i) = random_rotation(dmath::hash(rotation_seed, i));
        }
        return out;
    }();
    return table;
}

// Gradient noise is zero at every lattice point and nearly planar about it, so crests where an
// octave crosses zero run straight through the lattice; just off zero they curve.
constexpr double crest_level = 0.2;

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
        const Rotation& m = octave_rotations().at(static_cast<std::size_t>(octave));
        const double px = x * frequency;
        const double py = y * frequency;
        const double pz = z * frequency;
        const double n = simplex3(
            dmath::hash(seed, octave), (m[0] * px) + (m[1] * py) + (m[2] * pz),
            (m[3] * px) + (m[4] * py) + (m[5] * pz), (m[6] * px) + (m[7] * py) + (m[8] * pz));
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
        const double crest = 1.0 - (std::fabs(n - crest_level) / (1.0 + crest_level));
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
