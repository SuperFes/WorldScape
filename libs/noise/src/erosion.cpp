#include <ws/noise/erosion.hpp>

#include "octaves.hpp"

#include <ws/dmath/hash.hpp>
#include <ws/dmath/math.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace ws::noise {
namespace {

using dmath::Vec3;

// Pivots lie in the middle of their cells, so within this radius every point has the pivots of
// all eight cells around its nearest corner.
constexpr double pivot_margin = 0.3;
constexpr double reach = 1.25;
// Blended stripes this strong or stronger keep their full height; weaker ones, where the cells
// disagree, fade with their strength. About half the weight a point gathers on average.
constexpr double full_strength = 0.625;

// How strongly gully slopes turn later octaves against the ground's own slope: weak enough that
// smaller gullies join larger ones at sharp angles rather than crossing them.
constexpr double steering = 0.35;
// Within this much of a stripe's middle a gully's slope steers in proportion, so later octaves
// turn smoothly across it.
constexpr double sure_side = 0.3;
// Below this much steering the stripes' direction is unsure, so they fade out.
constexpr double sure_steering = 0.25;

double saturate(double t) noexcept {
    return std::clamp(t, 0.0, 1.0);
}

double ease_out(double t) noexcept {
    const double u = 1.0 - saturate(t);
    return 1.0 - (u * u);
}

double smoothstep(double t) noexcept {
    const double u = saturate(t);
    return u * u * (3.0 - (2.0 * u));
}

double soft_sign(double v) noexcept {
    return std::clamp(v / sure_side, -1.0, 1.0);
}

double unit_bits(std::uint64_t bits, int shift) noexcept {
    constexpr std::uint64_t mask = (std::uint64_t{1} << 21U) - 1U;
    return static_cast<double>((bits >> static_cast<unsigned>(shift)) & mask) /
           static_cast<double>(mask + 1U);
}

} // namespace

Stripes phacelle(std::uint64_t seed, const Vec3& p, const Vec3& across) noexcept {
    const auto cx = static_cast<std::int64_t>(std::floor(p.x));
    const auto cy = static_cast<std::int64_t>(std::floor(p.y));
    const auto cz = static_cast<std::int64_t>(std::floor(p.z));
    constexpr double spread = 1.0 - (2.0 * pivot_margin);
    constexpr double reach2 = reach * reach;
    double re = 0.0;
    double im = 0.0;
    for (std::int64_t i = cx - 1; i <= cx + 1; ++i) {
        for (std::int64_t j = cy - 1; j <= cy + 1; ++j) {
            for (std::int64_t k = cz - 1; k <= cz + 1; ++k) {
                const std::uint64_t bits = dmath::hash(seed, i, j, k);
                const Vec3 pivot{
                    .x = static_cast<double>(i) + pivot_margin + (spread * unit_bits(bits, 0)),
                    .y = static_cast<double>(j) + pivot_margin + (spread * unit_bits(bits, 21)),
                    .z = static_cast<double>(k) + pivot_margin + (spread * unit_bits(bits, 42))};
                const Vec3 d = p - pivot;
                const double r2 = dmath::dot(d, d);
                if (r2 >= reach2) {
                    continue;
                }
                const double fall = 1.0 - (r2 / reach2);
                const double w = fall * fall * fall;
                const dmath::SinCos sc = dmath::sincos(dmath::two_pi * dmath::dot(d, across));
                re += w * sc.cos;
                im += w * sc.sin;
            }
        }
    }
    const double strength = std::sqrt((re * re) + (im * im));
    if (strength == 0.0) {
        return {};
    }
    const double scale = std::min(1.0, strength / full_strength) / strength;
    return {.cosine = re * scale, .sine = im * scale};
}

double erosion(std::uint64_t seed, const Fractal& fractal, const ErosionGround& g, double cutoff) {
    detail::check(fractal);
    const double steepness = dmath::length(g.slope);
    double mask = saturate(steepness / g.full_slope);
    if (mask == 0.0) {
        return 0.0;
    }
    // The first octave runs straight down the ground whatever its steepness: gentle ground is
    // already worn less through the mask.
    Vec3 steer = g.slope / steepness;
    double fade = g.crest;
    double total = 0.0;
    double frequency = fractal.frequency;
    double amplitude = 1.0;
    double turn = steering;
    for (int octave = 0; octave < fractal.octaves; ++octave) {
        const double weight = detail::band_weight(frequency, cutoff);
        if (weight > 0.0) {
            const Vec3 side = dmath::cross(g.up, steer);
            const double sure = smoothstep(dmath::length(side) / sure_steering);
            const Vec3 across = dmath::normalized(side);
            const Stripes s = phacelle(dmath::hash(seed, octave), g.point * frequency, across);
            const double cosine = s.cosine * sure;
            const double sine = s.sine * sure;
            fade += (cosine - fade) * mask * weight;
            // Straight gullies: steering by little more than the sine's sign keeps later octaves
            // from curling round the ends of each stripe.
            const double strength = std::sqrt((cosine * cosine) + (sine * sine));
            steer = steer - (across * (soft_sign(sine) * strength * turn * weight));
            // Ridges and creases are done; only the open slopes between wear further. Masking
            // whatever the weight keeps the turn above from jumping where the sine changes sign.
            mask = ease_out(mask) * ease_out(std::fabs(sine));
        }
        total += amplitude * (fade - g.crest);
        turn *= fractal.gain * fractal.lacunarity;
        frequency *= fractal.lacunarity;
        amplitude *= fractal.gain;
    }
    return 0.5 * total;
}

} // namespace ws::noise
