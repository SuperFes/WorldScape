#pragma once

namespace ws::world::detail {

// Octaves from `wavelength` down to the leaf size, the finest detail the planet can hold.
// Halving exactly instead of taking a logarithm keeps the count identical on every machine.
inline int octaves_to_leaf(double wavelength, double leaf_size_m) {
    int octaves = 1;
    double finest = wavelength * 0.5;
    while (finest >= leaf_size_m && octaves < 32) {
        ++octaves;
        finest *= 0.5;
    }
    return octaves;
}

} // namespace ws::world::detail
