#pragma once

#include <ws/dmath/vec3.hpp>
#include <ws/noise/fractal.hpp>

#include <cstdint>

namespace ws::noise {

// Stripes of unit wavelength through cells of unit size. Each cell's stripes pivot on a point at
// random within it and the cells blend, so the stripes run whichever way each point asks without
// showing cells. Where neighbouring cells' stripes disagree the pattern weakens instead of
// breaking, so it is continuous wherever `across` is.
struct Stripes {
    // 1 along crests, -1 along troughs.
    double cosine = 0.0;
    // The quarter-turn partner: its slope along `across` is 2 pi times -cosine.
    double sine = 0.0;
};

// `across` is the unit direction the stripes vary along; they run perpendicular to it.
[[nodiscard]] Stripes phacelle(std::uint64_t seed, const dmath::Vec3& p,
                               const dmath::Vec3& across) noexcept;

// The ground being eroded at a point.
struct ErosionGround {
    // In the units of the fractal's frequency.
    dmath::Vec3 point;
    // Unit vector away from the ground.
    dmath::Vec3 up;
    // Uphill rise per unit run, perpendicular to `up`.
    dmath::Vec3 slope;
    // What gullies give way to where they fade, from -1 creases to 1 crests; 0 is the slope's
    // mean level.
    double crest = 0.0;
    // The slope at which gullies fully form; gentler ground wears less in proportion, flat ground
    // not at all.
    double full_slope = 1.0;
};

// Gullies worn down the slope: octaves of stripes each running down the slope left by the
// octaves before, so small gullies branch off the sides of larger ones and run into them, and
// each octave wears only what the larger ones left as open slope. The result is in
// [-amplitude_bound(), amplitude_bound()] and 0 on flat ground. Octaves above `cutoff` give way to
// the crests and creases of the larger ones, fading in within a factor of two as in fbm().
[[nodiscard]] double erosion(std::uint64_t seed, const Fractal& fractal, const ErosionGround& g,
                             double cutoff = no_cutoff);

} // namespace ws::noise
