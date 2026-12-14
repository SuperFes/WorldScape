#pragma once

#include <ws/tectonics/settings.hpp>
#include <ws/world/generation.hpp>

namespace ws::world::test {

// Tectonics coarse and short enough to run in a test.
constexpr tectonics::Settings quick_tectonics() {
    tectonics::Settings s;
    s.cells = 642;
    s.plates = 5;
    s.duration_myr = 40.0;
    return s;
}

constexpr GenerationSettings small_planet() {
    return {.radius_m = 1000.0, .relief_m = 80.0, .tectonics = quick_tectonics()};
}

} // namespace ws::world::test
