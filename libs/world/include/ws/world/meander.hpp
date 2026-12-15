#pragma once

#include <cstdint>
#include <span>
#include <vector>

namespace ws::world {

// How a river meanders at some distance `x` along the axis of its floodplain, in metres:
// bends repeating every `wavelength` down the valley, the channel turning up to `angle` radians
// from the axis between them, and never straying more than `limit` to either side.
struct MeanderStation {
    double x = 0.0;
    double wavelength = 1.0;
    double angle = 0.0;
    double limit = 0.0;
};

// A point of a channel in the frame of its floodplain's axis: `x` along the axis, `y` to its
// left, in metres.
struct MeanderPoint {
    double x = 0.0;
    double y = 0.0;
};

// Largest angle a meander turns from its axis: past it bends close on themselves.
inline constexpr double max_meander_angle = 1.9;

// How far a typical bend strays either side of its axis meandering at `angle` every
// `wavelength`: that of a sine-generated curve.
[[nodiscard]] double meander_amplitude(double wavelength, double angle);

// How far a channel meandering at `angle` every `wavelength` strays at its widest bends, its
// windiest reaches and largest bends together; it rarely strays farther.
[[nodiscard]] double meander_reach(double wavelength, double angle);

// A channel's course from (0, 0) to (`length`, 0) meandering as the stations say, interpolated
// linearly between them. Its heading follows Ferguson's disturbed periodic model, random noise
// through an oscillator tuned to the wavelength, so bends vary in size and spacing as a river's
// do; Kinoshita's terms skew and flatten them. How strongly it meanders wanders along it too,
// from nearly straight reaches to windier ones than the angle says. Bends fade out at either
// end, so the channel leaves and meets its ends along the axis. Points come every
// `steps_per_bend`-th of a bend's length along the channel. Deterministic for a seed.
[[nodiscard]] std::vector<MeanderPoint> meander(std::span<const MeanderStation> stations,
                                                double length, std::uint64_t seed,
                                                int steps_per_bend = 48);

} // namespace ws::world
