#include <ws/terrain/sample.hpp>

#include <ws/core/assert.hpp>

#include <cmath>

namespace ws::terrain {

Distance quantize_distance(double spacings) {
    WS_ASSERT(!std::isnan(spacings), "distance is NaN");
    const double steps = std::round(spacings * distance_steps_per_spacing);
    if (steps >= distance_max) {
        return distance_max;
    }
    if (steps <= distance_min) {
        return distance_min;
    }
    return static_cast<Distance>(steps);
}

} // namespace ws::terrain
