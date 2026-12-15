#pragma once

#include <ws/core/assert.hpp>
#include <ws/noise/fractal.hpp>

#include <cmath>

namespace ws::noise::detail {

inline bool within(double v, double lo, double hi) noexcept {
    return v > lo && v < hi;
}

inline void check(const Fractal& f) {
    const bool octaves_ok = f.octaves >= 1 && f.octaves <= 32;
    WS_ASSERT(octaves_ok, "fractal octaves must be in [1, 32]");
    WS_ASSERT(within(f.frequency, 0.0, no_cutoff), "fractal frequency must be finite and > 0");
    WS_ASSERT(within(f.lacunarity, 1.0, no_cutoff), "fractal lacunarity must be finite and > 1");
    const bool gain_ok = f.gain > 0.0 && f.gain <= 1.0;
    WS_ASSERT(gain_ok, "fractal gain must be in (0, 1]");
}

// 1 at or below cutoff / 2, 0 at or above cutoff, smooth between.
inline double band_weight(double frequency, double cutoff) noexcept {
    const double t = std::fmin(std::fmax((cutoff / frequency) - 1.0, 0.0), 1.0);
    return t * t * (3.0 - (2.0 * t));
}

} // namespace ws::noise::detail
