#pragma once

#include <cstdint>
#include <limits>

namespace ws::noise {

// Octaves of simplex noise, each `lacunarity` times the frequency and `gain` times the amplitude
// of the one before; the first has amplitude 1.
struct Fractal {
    int octaves = 6;
    double frequency = 1.0;
    double lacunarity = 2.0;
    double gain = 0.5;
};

inline constexpr double no_cutoff = std::numeric_limits<double>::infinity();

// Octaves above `cutoff` (cycles per unit) are skipped, and those within a factor of two below
// it fade in smoothly, so a coarse sampling never aliases detail it cannot represent and never
// pays for it. Pass half the sampling rate.

// Sum of signed octaves, |result| <= amplitude_bound().
[[nodiscard]] double fbm(std::uint64_t seed, const Fractal& fractal, double x, double y, double z,
                         double cutoff = no_cutoff);

// Sum of (1 - |octave - level| / (1 + level))^2 for a level just off zero: sharp crests along
// where octaves cross it, in [0, amplitude_bound()].
[[nodiscard]] double ridged(std::uint64_t seed, const Fractal& fractal, double x, double y,
                            double z, double cutoff = no_cutoff);

// Sum of every octave's amplitude, ignoring any cutoff: a hard bound for interval reasoning.
[[nodiscard]] double amplitude_bound(const Fractal& fractal);

} // namespace ws::noise
