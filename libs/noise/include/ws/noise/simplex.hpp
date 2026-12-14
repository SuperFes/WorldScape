#pragma once

#include <cstdint>

namespace ws::noise {

// Seeded 3D simplex gradient noise, bit-identical everywhere (see ws::dmath). Output is in
// [-1, 1]; the feature size is about one unit, so scale coordinates by the wanted frequency.
// Coordinates stay precise up to about 2^40 units from the origin.
[[nodiscard]] double simplex3(std::uint64_t seed, double x, double y, double z) noexcept;

} // namespace ws::noise
