#pragma once

#include <cstdint>
#include <span>
#include <vector>

namespace ws::world {

// How a river meanders at some distance `x` along the axis of its floodplain, in metres:
// bends repeating every `wavelength` down the valley, the channel `width` wide turning up to
// `angle` radians from the axis between them, and never straying more than `limit` to either
// side.
struct MeanderStation {
    double x = 0.0;
    double wavelength = 1.0;
    double angle = 0.0;
    double limit = 0.0;
    double width = 0.0;
};

// A point of a channel in the frame of its floodplain's axis: `x` along the axis, `y` to its
// left, in metres.
struct MeanderPoint {
    double x = 0.0;
    double y = 0.0;
};

// A loop of channel the river abandoned where it cut across the neck of a bend, or what is left
// of one after younger channels wore the rest away. `age` runs from 0, cut off as the river
// took its present course, toward 1, the oldest the floodplain still shows.
struct Oxbow {
    std::vector<MeanderPoint> points;
    double age = 0.0;
};

// A river's course across its floodplain, and the loops it and the courses it ran before left
// behind, youngest first.
struct Meanders {
    std::vector<MeanderPoint> course;
    std::vector<Oxbow> oxbows;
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
// end, so the channel leaves and meets its ends along the axis. Where a bend closes on itself
// the river cuts across its neck, abandoning the loop. The courses it ran before cut off loops
// of their own, and what younger channels left of those lies across the floodplain too. Points
// come every `steps_per_bend`-th of a bend's length along the channel. Deterministic for a seed.
[[nodiscard]] Meanders meander(std::span<const MeanderStation> stations, double length,
                               std::uint64_t seed, int steps_per_bend = 48);

} // namespace ws::world
